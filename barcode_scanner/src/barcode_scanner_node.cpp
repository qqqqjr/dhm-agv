/**
 * barcode_scanner_node - 读取扫码枪 evdev 事件, 发布条码到 ROS2 话题
 *
 * 扫码枪作为 HID 键盘设备, 扫码后模拟键盘输入一串字符 + 回车。
 * 本节点从 /dev/input/event* 直接读取按键事件, 累积字符,
 * 检测到 Enter 后发布完整条码。
 *
 * 发布话题:
 *   /barcode  (std_msgs/msg/String)
 *
 * 参数:
 *   device_path   : evdev 设备路径 (默认 /dev/input/event0)
 *   publish_topic : 发布话题名 (默认 /barcode)
 */
#include <fcntl.h>
#include <unistd.h>
#include <linux/input.h>
#include <linux/input-event-codes.h>

#include <array>
#include <string>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

// ── 键盘码到字符的映射表 ──────────────────────────────────
// 索引即 linux input key code, 存储对应的 ASCII 字符(未按 Shift)
// 数组中 '\0' 表示无映射(如功能键)
static const std::array<char, KEY_MAX> kKeyToChar = []() {
    std::array<char, KEY_MAX> map{};
    // 数字行
    map[KEY_1] = '1';  map[KEY_2] = '2';  map[KEY_3] = '3';
    map[KEY_4] = '4';  map[KEY_5] = '5';  map[KEY_6] = '6';
    map[KEY_7] = '7';  map[KEY_8] = '8';  map[KEY_9] = '9';
    map[KEY_0] = '0';
    // 字母
    map[KEY_A] = 'a';  map[KEY_B] = 'b';  map[KEY_C] = 'c';
    map[KEY_D] = 'd';  map[KEY_E] = 'e';  map[KEY_F] = 'f';
    map[KEY_G] = 'g';  map[KEY_H] = 'h';  map[KEY_I] = 'i';
    map[KEY_J] = 'j';  map[KEY_K] = 'k';  map[KEY_L] = 'l';
    map[KEY_M] = 'm';  map[KEY_N] = 'n';  map[KEY_O] = 'o';
    map[KEY_P] = 'p';  map[KEY_Q] = 'q';  map[KEY_R] = 'r';
    map[KEY_S] = 's';  map[KEY_T] = 't';  map[KEY_U] = 'u';
    map[KEY_V] = 'v';  map[KEY_W] = 'w';  map[KEY_X] = 'x';
    map[KEY_Y] = 'y';  map[KEY_Z] = 'z';
    // 小键盘数字
    map[KEY_KP0] = '0';  map[KEY_KP1] = '1';  map[KEY_KP2] = '2';
    map[KEY_KP3] = '3';  map[KEY_KP4] = '4';  map[KEY_KP5] = '5';
    map[KEY_KP6] = '6';  map[KEY_KP7] = '7';  map[KEY_KP8] = '8';
    map[KEY_KP9] = '9';
    // 符号
    map[KEY_SPACE]      = ' ';
    map[KEY_MINUS]      = '-';
    map[KEY_EQUAL]      = '=';
    map[KEY_LEFTBRACE]  = '[';
    map[KEY_RIGHTBRACE] = ']';
    map[KEY_SEMICOLON]  = ';';
    map[KEY_APOSTROPHE] = '\'';
    map[KEY_COMMA]      = ',';
    map[KEY_DOT]        = '.';
    map[KEY_SLASH]      = '/';
    map[KEY_BACKSLASH]  = '\\';
    map[KEY_GRAVE]      = '`';
    map[KEY_TAB]        = '\t';
    return map;
}();

// Shift + key 映射: 常用符号的 Shift 版本
static char shift_variant(char c) {
    switch (c) {
        case '1': return '!';  case '2': return '@';  case '3': return '#';
        case '4': return '$';  case '5': return '%';  case '6': return '^';
        case '7': return '&';  case '8': return '*';  case '9': return '(';
        case '0': return ')';  case '-': return '_';  case '=': return '+';
        case '[': return '{';  case ']': return '}';  case ';': return ':';
        case '\'': return '"'; case ',': return '<';  case '.': return '>';
        case '/': return '?';  case '\\': return '|'; case '`': return '~';
        default:  break;
    }
    // 字母大写
    if (c >= 'a' && c <= 'z') return c - 32;
    return c;
}

class BarcodeScannerNode : public rclcpp::Node {
public:
    BarcodeScannerNode() : Node("barcode_scanner") {
        declare_parameter("device_path", "/dev/input/event9");
        declare_parameter("publish_topic", "/barcode");

        device_path_  = get_parameter("device_path").as_string();
        publish_topic_ = get_parameter("publish_topic").as_string();

        pub_ = create_publisher<std_msgs::msg::String>(publish_topic_, 10);

        RCLCPP_INFO(get_logger(),
            "扫码枪节点启动, device=%s, topic=%s",
            device_path_.c_str(), publish_topic_.c_str());

        open_device();

        // 用 wall timer 轮询设备, ~200Hz
        timer_ = create_wall_timer(
            std::chrono::milliseconds(5),
            std::bind(&BarcodeScannerNode::poll_events, this));
    }

    ~BarcodeScannerNode() override {
        if (fd_ >= 0) close(fd_);
    }

private:
    void open_device() {
        fd_ = open(device_path_.c_str(), O_RDONLY | O_NONBLOCK);
        if (fd_ < 0) {
            RCLCPP_ERROR(get_logger(),
                "无法打开设备 %s (errno=%d). 尝试 sudo usermod -a -G input $USER 后重新登录",
                device_path_.c_str(), errno);
        } else {
            // 抓取设备独占访问, 防止字符同时输入到终端
            ioctl(fd_, EVIOCGRAB, 1);
            RCLCPP_INFO(get_logger(), "设备 %s 打开成功", device_path_.c_str());
        }
    }

    void poll_events() {
        if (fd_ < 0) {
            // 每隔 2 秒重试打开设备(热插拔恢复)
            static auto last_retry = std::chrono::steady_clock::now();
            auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration_cast<std::chrono::seconds>(now - last_retry).count() >= 2) {
                last_retry = now;
                open_device();
            }
            return;
        }

        struct input_event ev;
        ssize_t n;
        while ((n = read(fd_, &ev, sizeof(ev))) == sizeof(ev)) {
            if (ev.type != EV_KEY) continue;

            // 修饰键按下/释放(跟踪 Shift 状态)
            if (ev.code == KEY_LEFTSHIFT || ev.code == KEY_RIGHTSHIFT) {
                shift_pressed_ = (ev.value != 0);  // 0=释放, 1=按下, 2=长按
                continue;
            }

            // 只处理按下事件 (value == 1) 和 长按重复 (value == 2)
            if (ev.value != 1 && ev.value != 2) continue;

            process_key(ev.code);
        }
        // n < 0 && errno == EAGAIN → 无数据, 正常
    }

    void process_key(unsigned int code) {
        // ── Enter: 条码结束 ──
        if (code == KEY_ENTER || code == KEY_KPENTER) {
            if (!buffer_.empty()) {
                auto msg = std::make_unique<std_msgs::msg::String>();
                msg->data = buffer_;
                pub_->publish(std::move(msg));
                RCLCPP_INFO(get_logger(), "扫码: [%s]", buffer_.c_str());
                buffer_.clear();
            }
            return;
        }

        // ── 普通按键 ──
        char ch = kKeyToChar[code];
        if (ch == '\0') return;  // 非可打印键

        if (shift_pressed_) ch = shift_variant(ch);

        buffer_ += ch;
    }

    std::string device_path_;
    std::string publish_topic_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    int fd_ = -1;
    std::string buffer_;
    bool shift_pressed_ = false;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BarcodeScannerNode>());
    rclcpp::shutdown();
    return 0;
}

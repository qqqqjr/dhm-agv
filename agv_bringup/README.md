# agv_bringup

AGV 开机自启聚合 launch 包。将 `robot_mapping/base.launch.py` 与 `joy_ctrl_ros2/car_control.launch.py`
聚合到一个入口 `bringup.launch.py`，并通过 systemd 服务实现开机自动启动。

## 目录结构

```
src/agv_bringup/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/agv_bringup
├── agv_bringup/__init__.py
├── launch/
│   └── bringup.launch.py      # 聚合两个 launch 的入口
├── scripts/
│   └── start_agv.sh           # source 环境 + 启动 launch 的脚本
└── config/
    └── agv_bringup.service    # systemd 服务模板
```

## 一、构建

在板子上（`/home/ztl/agv_robot`）：

```bash
cd /home/ztl/agv_robot
source /opt/ros/humble/setup.bash
colcon build --packages-select agv_bringup
source install/setup.bash
```

## 二、手动验证聚合 launch

构建后先用一条命令验证聚合是否正确：

```bash
ros2 launch agv_bringup bringup.launch.py
```

应看到 `base.launch.py`（odom_node、motor_controller_node、lidar、imu 等）与
`car_control.launch.py`（joy_node、car_controller）全部启动。`Ctrl+C` 退出。

> 说明：聚合后等价于依次执行你原来的两条命令。若 `base.launch.py` 内部依赖的包
> （如 `bluesea2`）缺失，需先解决，否则聚合会在此处失败。

## 三、开机自启（systemd）

### 1. 赋予脚本执行权限

```bash
chmod +x /home/ztl/agv_robot/src/agv_bringup/scripts/start_agv.sh
```

### 2. 拷贝服务文件到系统目录

```bash
sudo cp /home/ztl/agv_robot/src/agv_bringup/config/agv_bringup.service \
        /etc/systemd/system/agv_bringup.service
```

> 若 `start_agv.sh` 路径或 ROS 版本有变化，请修改 `agv_bringup.service` 中
> `ExecStart` 和 `User`、`WorkingDirectory` 后再拷贝。

### 3. 重新加载并启用

```bash
sudo systemctl daemon-reload
sudo systemctl enable agv_bringup   # 开机自启
```

### 4. 立即启动测试（不重启）

```bash
sudo systemctl start agv_bringup
```

### 5. 查看状态与日志

```bash
systemctl status agv_bringup          # 服务状态
journalctl -u agv_bringup -f          # 实时日志
```

## 四、常用操作

| 操作 | 命令 |
|------|------|
| 停止服务 | `sudo systemctl stop agv_bringup` |
| 取消开机自启 | `sudo systemctl disable agv_bringup` |
| 重启服务 | `sudo systemctl restart agv_bringup` |
| 查看服务是否启用 | `systemctl is-enabled agv_bringup` |

## 五、注意事项

1. **串口/设备权限**：服务以 `User=ztl` 运行，请确保 `ztl` 用户对串口设备
   （如 `/dev/ttyS3`、雷达 USB）有访问权限，否则 IMU/雷达节点可能失败。
2. **网络等待**：若依赖网卡/上位机通信，可在 `start_agv.sh` 中取消 `sleep 5` 的注释。
3. **崩溃重启**：服务配置了 `Restart=on-failure`，进程异常退出会自动重启；
   但 `ros2 launch` 主进程正常退出（如收到 SIGINT）不会触发重启。
4. **日志**：launch 输出写入 journald，排查问题用 `journalctl -u agv_bringup -f`。

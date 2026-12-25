import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

class FaceRecognitionNode(Node):
    def __init__(self):
        super().__init__('face_recognition_node')

        self.bridge = CvBridge()

        # 打开摄像头 /dev/video1
        self.cap = cv2.VideoCapture(1)  # 1对应/dev/video1

        if not self.cap.isOpened():
            self.get_logger().error('Cannot open camera /dev/video1')
            exit(1)

        # 发布带人脸标记的图像话题
        self.pub = self.create_publisher(Image, 'face_recognition/image', 10)

        # 加载Haar Cascade人脸检测模型
        self.face_cascade = cv2.CascadeClassifier('/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml')

        # 定时器，30Hz采集处理
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('Failed to grab frame')
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # 检测人脸
        faces = self.face_cascade.detectMultiScale(
            gray,
            scaleFactor=1.05,       # 更细的尺度步长
            minNeighbors=3,         # 减少邻居数，检测更敏感
            minSize=(20, 20),       # 更小的人脸也能检测
            flags=cv2.CASCADE_SCALE_IMAGE
        )


        # 标记人脸
        for (x, y, w, h) in faces:
            cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)

        # 显示窗口
        cv2.imshow('Face Recognition', frame)
        cv2.waitKey(1)  # 必须调用，刷新窗口

        # 转换为ROS图像消息并发布
        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        self.pub.publish(img_msg)

    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()  # 关闭所有OpenCV窗口
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = FaceRecognitionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

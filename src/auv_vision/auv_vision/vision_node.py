"""AUV 视觉算法的 ROS 2 生命周期节点封装。

每个进程只运行一种检测器。节点仅在 active 状态创建相机订阅，从而保证 inactive 和
unconfigured 状态不会转换图像或执行 OpenCV，适合 CPU 性能有限的卡片电脑。
"""
import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from auv_interfaces.msg import VisionDetection
from .detectors import detect_black_arrow, detect_black_square, detect_line, detect_yellow


# 配置阶段会校验 detector_type，避免参数拼写错误后节点表面激活却没有输出。
VALID_DETECTORS = ('black_arrow', 'yellow_marker', 'black_square', 'guide_line')


class VisionLifecycleNode(LifecycleNode):
    """只运行一种识别算法、独立管理相机订阅的生命周期节点。"""

    def __init__(self):
        """声明所有参数；构造阶段不创建订阅和发布器。"""
        super().__init__('vision_detector')
        # launch 文件会为四个节点覆盖 detector_type 和节点名称。
        self.declare_parameter('detector_type', 'black_arrow')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('yellow_shape', 'triangle')
        self.declare_parameter('yellow_hsv_low', [18, 80, 70])
        self.declare_parameter('yellow_hsv_high', [40, 255, 255])
        self.declare_parameter('black_value_max', 75)
        self.declare_parameter('white_line_value_min', 160)
        self.declare_parameter('white_line_saturation_max', 80)
        self.declare_parameter('min_marker_area', 500.0)
        self.declare_parameter('min_line_area', 800.0)
        self.declare_parameter('line_roi_top', 0.35)
        self.declare_parameter('line_layers', 5)
        self.declare_parameter('publish_debug', False)
        # ROS 通信实体在 configure/activate 回调中按需创建。
        self.bridge = None
        self.pub = None
        self.debug_pub = None
        self.sub = None

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        """unconfigured -> inactive：检查配置并创建生命周期发布器。"""
        detector = self.get_parameter('detector_type').value
        if detector not in VALID_DETECTORS:
            self.get_logger().error(f'Unknown detector_type={detector}; choose {VALID_DETECTORS}')
            return TransitionCallbackReturn.FAILURE
        # CvBridge 负责 sensor_msgs/Image 与 NumPy BGR 图像之间的转换。
        self.bridge = CvBridge()
        self.pub = self.create_lifecycle_publisher(
            VisionDetection, '/auv/vision/detections', 10)
        if self.get_parameter('publish_debug').value:
            self.debug_pub = self.create_lifecycle_publisher(Image, '~/debug_image', 2)
        self.get_logger().info(f'Configured {detector}; camera is not subscribed yet')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        """inactive -> active：激活发布器并开始订阅相机。"""
        # 先让 LifecycleNode 激活全部生命周期发布器，再接收第一帧图像。
        super().on_activate(state)
        topic = self.get_parameter('image_topic').value
        self.sub = self.create_subscription(
            Image, topic, self._image_cb, qos_profile_sensor_data)
        self.get_logger().info(
            f'Activated {self.get_parameter("detector_type").value} on {topic}')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        """active -> inactive：立即停止相机数据和 OpenCV 运算。"""
        # 销毁订阅而不是只用布尔变量跳过回调，可同时节省 DDS 接收和图像反序列化开销。
        if self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None
        super().on_deactivate(state)
        self.get_logger().info('Deactivated; camera subscription released')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        """inactive -> unconfigured：释放通信实体和图像转换器。"""
        if self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None
        if self.pub is not None:
            self.destroy_publisher(self.pub)
            self.pub = None
        if self.debug_pub is not None:
            self.destroy_publisher(self.debug_pub)
            self.debug_pub = None
        self.bridge = None
        self.get_logger().info('Cleaned up detector resources')
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        """进入 finalized 前释放仍存在的相机订阅。"""
        if self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None
        self.bridge = None
        return TransitionCallbackReturn.SUCCESS

    def _detect(self, frame):
        """根据 detector_type 仅调用当前节点对应的一种 OpenCV 算法。"""
        detector = self.get_parameter('detector_type').value
        value_max = self.get_parameter('black_value_max').value
        marker_area = self.get_parameter('min_marker_area').value
        if detector == 'black_arrow':
            return detect_black_arrow(frame, value_max, marker_area)[0]
        if detector == 'black_square':
            return detect_black_square(frame, value_max, marker_area)[0]
        if detector == 'guide_line':
            return detect_line(frame,
                self.get_parameter('white_line_value_min').value,
                self.get_parameter('min_line_area').value,
                self.get_parameter('line_roi_top').value,
                self.get_parameter('line_layers').value,
                self.get_parameter('white_line_saturation_max').value)[0]
        return detect_yellow(frame, self.get_parameter('yellow_shape').value,
            tuple(self.get_parameter('yellow_hsv_low').value),
            tuple(self.get_parameter('yellow_hsv_high').value), marker_area)[0]

    def _image_cb(self, image_msg):
        """处理一帧相机图像，发布检测结果以及可选调试图。"""
        try:
            # 强制转换为 BGR8，确保 detectors.py 的颜色空间输入一致。
            frame = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding='bgr8')
            detection = self._detect(frame)
        except Exception as exc:
            self.get_logger().error(f'Frame processing failed: {exc}')
            return
        # 即使本帧未检测到目标也发布 detected=false，控制器可据此处理目标丢失。
        detector = self.get_parameter('detector_type').value
        class_id = ('yellow_' + self.get_parameter('yellow_shape').value
                    if detector == 'yellow_marker' else detector)
        msg = VisionDetection(header=image_msg.header, class_id=class_id,
                              detected=detection is not None)
        if detection is not None:
            msg.class_id = detection.class_id
            msg.confidence = float(detection.confidence)
            msg.center_x, msg.center_y = float(detection.center_x), float(detection.center_y)
            msg.width, msg.height = float(detection.width), float(detection.height)
            msg.angle = float(detection.angle)
        self.pub.publish(msg)
        # 调试图会产生一次图像复制和 DDS 发布，正式比赛默认不创建该发布器。
        if self.debug_pub is not None:
            debug = frame.copy()
            if detection is not None:
                cv2.drawContours(debug, [detection.contour], -1, (0, 255, 255), 3)
                for x, y in detection.layer_centers:
                    cv2.circle(debug, (round(x), round(y)), 5, (0, 0, 255), -1)
                cv2.putText(debug,
                    f'{detection.class_id} err={detection.center_x:+.3f} '
                    f'angle={detection.angle:+.1f}', (15, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2, cv2.LINE_AA)
            out = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
            out.header = image_msg.header
            self.debug_pub.publish(out)


def main(args=None):
    """初始化 ROS 2 并运行生命周期节点，直到退出或收到 Ctrl+C。"""
    rclpy.init(args=args)
    node = VisionLifecycleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

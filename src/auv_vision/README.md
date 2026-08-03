# WUURC AUV ROS 2 视觉识别包

`auv_vision` 是面向 WUURC 2026 AUV 项目的低资源视觉包，使用 OpenCV 完成以下任务：

- 黑色方向箭头识别与方向角计算；
- 黄色三角形识别；
- 赛规版本的黄色圆形识别；
- 黑色正方形识别；
- 白色引导线分层循线，综合计算横向误差和航向误差。

本包不需要 YOLO、神经网络权重或训练数据集，算法由 HSV 分割、形态学处理、轮廓近似、
凸包、PCA 主方向分析和直线拟合组成。四种识别分别运行在 ROS 2 生命周期节点中，只有
`active` 状态的节点才订阅并处理相机图像。

> 赛规说明：提供的 WUURC 2026 草案写的是“黄色圆形泄漏标志”和“黑色方块污染标志”。
> 本项目同时保留用户要求的黄色三角形，可通过 `yellow_shape` 参数切换。

## 一、软件结构

```text
auv_vision/
├── auv_vision/
│   ├── detectors.py        # 与 ROS 无关的纯 OpenCV 算法
│   └── vision_node.py      # ROS 2 LifecycleNode 封装
├── config/vision.yaml      # 相机、颜色和面积阈值
├── launch/vision.launch.py # 启动四个生命周期节点
├── test/test_detectors.py  # 合成图像算法测试
├── package.xml
└── setup.py
```

检测结果消息定义位于 `auv_interfaces/msg/VisionDetection.msg`。

## 二、依赖和编译

推荐 Ubuntu 22.04、ROS 2 Humble、Python 3.10：

```bash
sudo apt update
sudo apt install ros-${ROS_DISTRO}-cv-bridge python3-opencv python3-numpy

cd ~/2026WUURC-AUV
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to auv_vision
source install/setup.bash
```

相机必须发布 `sensor_msgs/msg/Image`。默认输入话题为 `/camera/image_raw`，可以在
`config/vision.yaml` 中修改。

## 三、生命周期管理

启动文件会创建四个处于 `unconfigured` 状态的节点：

| 节点 | 功能 | `detector_type` |
| --- | --- | --- |
| `/auv/vision/arrow_detector` | 黑色箭头 | `black_arrow` |
| `/auv/vision/yellow_detector` | 黄色三角形/圆形 | `yellow_marker` |
| `/auv/vision/square_detector` | 黑色方块 | `black_square` |
| `/auv/vision/line_detector` | 循线/管道跟踪 | `guide_line` |

```bash
ros2 launch auv_vision vision.launch.py
```

生命周期状态和资源占用关系：

| 状态 | 相机订阅 | OpenCV 计算 | 说明 |
| --- | --- | --- | --- |
| `unconfigured` | 无 | 无 | 初始状态，占用最低 |
| `inactive` | 无 | 无 | 已创建发布器，等待激活 |
| `active` | 有 | 有 | 正常处理图像 |
| `finalized` | 无 | 无 | 节点结束 |

激活箭头识别：

```bash
ros2 lifecycle set /auv/vision/arrow_detector configure
ros2 lifecycle set /auv/vision/arrow_detector activate
```

从箭头识别切换到循线：

```bash
ros2 lifecycle set /auv/vision/arrow_detector deactivate
ros2 lifecycle set /auv/vision/arrow_detector cleanup

ros2 lifecycle set /auv/vision/line_detector configure
ros2 lifecycle set /auv/vision/line_detector activate
```

查看状态：

```bash
ros2 lifecycle nodes
ros2 lifecycle get /auv/vision/line_detector
```

合法的主要转换顺序为：

```text
unconfigured --configure--> inactive --activate--> active
active --deactivate--> inactive --cleanup--> unconfigured
```

请勿直接从 `active` 执行 `cleanup`，应先执行 `deactivate`。停用时节点会销毁相机订阅，
因此不会继续接收、转换或处理图像。

## 四、话题和消息

### 输入

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | BGR/RGB 相机图像，由 `cv_bridge` 转为 BGR8 |

### 输出

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/auv/vision/detections` | `auv_interfaces/msg/VisionDetection` | 所有检测节点共用的结果话题 |
| `/auv/vision/<node>/debug_image` | `sensor_msgs/msg/Image` | 可选调试图，默认关闭 |

`VisionDetection` 字段：

| 字段 | 含义 |
| --- | --- |
| `class_id` | `black_arrow`、`yellow_triangle`、`yellow_circle`、`black_square` 或 `guide_line` |
| `detected` | 当前帧是否识别到目标；未识别到也会发布一条 `false` 消息 |
| `confidence` | 基于轮廓几何计算的 0～1 评分，不是神经网络概率 |
| `center_x` | 普通目标为横向归一化坐标；循线时为各层白线中心加权得到的综合误差，左侧约为 -1，中心为 0，右侧约为 +1 |
| `center_y` | 目标中心纵向归一化坐标，上方约为 -1，下方约为 +1 |
| `width/height` | 包围框相对图像宽高的比例 |
| `angle` | 箭头或引导线方向角，0° 向上，+90° 向右，-90° 向左 |

查看结果：

```bash
ros2 topic echo /auv/vision/detections
```

循线检测把 ROI 水平划分为多层，分别计算每层白线中心；近处（画面下方）层的权重较高，
综合后的归一化误差发布到 `center_x`，各层中心拟合出的航向误差发布到 `angle`。控制前应增加
连续帧确认和丢失超时，避免单帧噪声直接触发推进器动作。

## 五、参数

参数位于 `config/vision.yaml`：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `image_topic` | `/camera/image_raw` | 相机输入话题 |
| `yellow_shape` | `triangle` | `triangle`、`circle` 或 `any` |
| `yellow_hsv_low` | `[18,80,70]` | 黄色 HSV 下限 |
| `yellow_hsv_high` | `[40,255,255]` | 黄色 HSV 上限 |
| `black_value_max` | `75` | HSV 中黑色最大亮度 V |
| `white_line_value_min` | `160` | 白线 HSV 最小亮度 V |
| `white_line_saturation_max` | `80` | 白线 HSV 最大饱和度 S |
| `min_marker_area` | `500.0` | 标志最小像素面积 |
| `min_line_area` | `800.0` | 引导线最小像素面积 |
| `line_roi_top` | `0.35` | 循线 ROI 顶边占图像高度比例 |
| `line_layers` | `5` | 循线 ROI 的水平分层数量，最小为 2 |
| `publish_debug` | `false` | 是否发布绘制轮廓后的调试图 |

比赛若使用赛规中的黄色圆形：

```yaml
yellow_shape: circle
```

调试期间开启图像输出：

```yaml
publish_debug: true
```

随后运行：

```bash
rqt_image_view
```

选择对应节点的 `debug_image`。正式比赛建议关闭调试图，以节省 CPU、内存复制和 DDS 带宽。

## 六、水下调参建议

1. 固定相机曝光、白平衡和增益，避免 HSV 阈值随画面自动变化。
2. 在比赛实际水深 1～2 米、相同灯光和池底材料下录制 rosbag。
3. 先调颜色阈值，使二值掩膜只保留目标，再调最小面积。
4. 目标距离较远时适当减小面积阈值，但过小会引入池底噪点。
5. 白线漏检时可降低 `white_line_value_min`；反光误检时应提高亮度下限或降低
   `white_line_saturation_max`，并适当提高面积阈值。
6. 循线只在画面下部搜索；若白线较早进入画面，可减小 `line_roi_top`。
7. 至少使用多段不同浑浊度、不同方向和不同距离的视频回放验证。

## 七、测试

纯 OpenCV 检测代码不依赖 ROS，可以在安装 OpenCV、NumPy 和 pytest 后运行：

```bash
cd ~/2026WUURC-AUV
PYTHONPATH=src/auv_vision python3 -m pytest src/auv_vision/test/test_detectors.py -v
```

单元测试使用合成图像验证三角形、圆形、方块、箭头方向和循线误差。合成图测试通过不代表
水下实景一定可靠，最终仍需使用实际相机录像标定。

## 八、低资源运行建议

- 同一时间只激活当前任务需要的一个检测节点；
- `publish_debug` 保持为 `false`；
- 相机优先使用 640×480 或 640×360，避免无必要的 1080p 处理；
- 相机帧率可先设为 10～15 FPS；
- 完成一个任务后执行 `deactivate`，需要进一步释放对象时执行 `cleanup`；
- 使用 `top`、`htop` 或 `ros2 topic hz` 检查 CPU 和实际帧率。

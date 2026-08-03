std_msgs/Header header
# 目标类别名称，例如 black_arrow、yellow_triangle、black_square、guide_line。
string class_id
# 当前图像帧是否检测到该类目标；false 时其余数值字段保持默认值。
bool detected
# 由轮廓几何计算的 0~1 评分，并非神经网络概率。
float32 confidence
# 归一化图像坐标：图像中心为 (0,0)，上下左右边缘约为 +/-1。
# guide_line 的 center_x 为各层白线中心加权后的综合横向误差。
float32 center_x
float32 center_y
# 包围框宽高除以图像宽高，取值通常在 0~1。
float32 width
float32 height
# 箭头/线方向角：0°向上，+90°向右；循线时表示相对图像竖直方向的切线角。
float32 angle

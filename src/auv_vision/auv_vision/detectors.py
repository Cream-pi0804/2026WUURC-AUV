"""AUV 视觉识别的纯 OpenCV 实现。

本模块刻意不导入任何 ROS 2 库，因此既可以由生命周期节点调用，也可以直接使用图片或
录像进行离线调参。所有输入图像均应为 OpenCV BGR 排列，检测函数统一返回
``(Detection | None, binary_mask)``。
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass
class Detection:
    """单个目标的内部检测结果。

    坐标和尺寸均经过归一化，避免控制器依赖某个固定相机分辨率。contour 只用于调试绘图，
    不会直接放入 ROS 消息。
    """
    class_id: str
    confidence: float
    center_x: float
    center_y: float
    width: float
    height: float
    angle: float = 0.0
    contour: np.ndarray | None = None
    # 循线时保存每个有效水平层的像素坐标，仅用于调试图，不写入 ROS 消息。
    layer_centers: tuple[tuple[float, float], ...] = ()


def _morph(mask: np.ndarray, size: int = 5) -> np.ndarray:
    """对二值掩膜先开运算去除噪点，再闭运算填补目标内部的小孔。"""
    # 椭圆核对水下目标的圆角和透视畸变比矩形核更温和。
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def _geometry(contour: np.ndarray, shape: tuple[int, ...]):
    """把轮廓包围框转换为中心为零的归一化位置与相对尺寸。"""
    h, w = shape[:2]
    x, y, bw, bh = cv2.boundingRect(contour)
    return ((x + bw / 2 - w / 2) / (w / 2),
            (y + bh / 2 - h / 2) / (h / 2), bw / w, bh / h)


def _contours(mask: np.ndarray, min_area: float):
    """提取外轮廓并过滤小于阈值的反光、悬浮物和压缩噪声。"""
    found, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return [c for c in found if cv2.contourArea(c) >= min_area]


def black_mask(bgr: np.ndarray, value_max: int = 75, saturation_max: int = 255):
    """根据 HSV 亮度 V 提取黑色区域并进行形态学降噪。"""
    # 黑色主要由亮度判断，因此色相覆盖完整范围，允许黑色材料出现轻微偏色。
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return _morph(cv2.inRange(hsv, (0, 0, 0), (179, saturation_max, value_max)))


def white_mask(bgr: np.ndarray, value_min: int = 160, saturation_max: int = 80):
    """根据 HSV 的高亮度、低饱和度提取白色区域。"""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return _morph(cv2.inRange(hsv, (0, 0, value_min),
                              (179, saturation_max, 255)))


def detect_yellow(bgr: np.ndarray, shape_name='triangle', hsv_low=(18, 80, 70),
                  hsv_high=(40, 255, 255), min_area=500.0):
    """识别黄色三角形或圆形。

    shape_name 可取 triangle、circle 或 any。圆形使用圆度判定，三角形使用多边形顶点数
    判定；返回面积最大的合格目标，以避免同时跟踪多个候选物。
    """
    # 在 HSV 空间分离颜色，通常比直接使用水下变化明显的 BGR 通道稳定。
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = _morph(cv2.inRange(hsv, np.array(hsv_low), np.array(hsv_high)))
    best = None
    for contour in _contours(mask, min_area):
        area = cv2.contourArea(contour)
        perimeter = cv2.arcLength(contour, True)
        # Douglas-Peucker 近似把密集轮廓点简化为形状顶点。
        approx = cv2.approxPolyDP(contour, 0.035 * perimeter, True)
        # 理想圆的 circularity 为 1；不规则目标会明显降低。
        circularity = 4 * math.pi * area / max(perimeter * perimeter, 1.0)
        is_triangle = len(approx) == 3
        is_circle = len(approx) >= 6 and circularity > 0.68
        if not (shape_name == 'any' and (is_triangle or is_circle)
                or shape_name == 'triangle' and is_triangle
                or shape_name == 'circle' and is_circle):
            continue
        # 评分仅表示轮廓符合程度，不是机器学习模型的统计置信概率。
        score = min(1.0, (0.65 + 0.35 * circularity) if is_circle else
                    0.7 + 0.3 * min(area / max(cv2.contourArea(cv2.convexHull(contour)), 1), 1))
        kind = 'yellow_triangle' if is_triangle else 'yellow_circle'
        candidate = Detection(kind, score, *_geometry(contour, bgr.shape), contour=contour)
        if best is None or area > cv2.contourArea(best.contour):
            best = candidate
    return best, mask


def detect_black_square(bgr: np.ndarray, value_max=75, min_area=500.0):
    """识别黑色正方形，并过滤矩形、箭头和不规则黑色阴影。"""
    mask = black_mask(bgr, value_max)
    best = None
    for contour in _contours(mask, min_area):
        area = cv2.contourArea(contour)
        perimeter = cv2.arcLength(contour, True)
        approx = cv2.approxPolyDP(contour, 0.035 * perimeter, True)
        # 正方形应有四个顶点且是凸多边形。
        if len(approx) != 4 or not cv2.isContourConvex(approx):
            continue
        rect = cv2.minAreaRect(contour)
        rw, rh = rect[1]
        # minAreaRect 可适应目标旋转；边长比接近 1 才像正方形。
        ratio = min(rw, rh) / max(rw, rh, 1.0)
        # fill 衡量轮廓对旋转包围框的填充程度，用于排除残缺轮廓。
        fill = area / max(rw * rh, 1.0)
        if ratio < 0.70 or fill < 0.72:
            continue
        score = min(1.0, 0.5 * ratio + 0.5 * fill)
        candidate = Detection('black_square', score, *_geometry(contour, bgr.shape),
                              angle=float(rect[2]), contour=contour)
        if best is None or area > cv2.contourArea(best.contour):
            best = candidate
    return best, mask


def detect_black_arrow(bgr: np.ndarray, value_max=75, min_area=500.0):
    """识别黑色箭头，并通过 PCA 估计箭头指向。

    箭头是带凹陷的非凸多边形，因此先用顶点数和 solidity 排除方块、圆形及细线，再比较
    PCA 主轴两端宽度。箭头尖端比尾端窄，最终角度定义为 0° 向上、+90° 向右。
    """
    mask = black_mask(bgr, value_max)
    best = None
    for contour in _contours(mask, min_area):
        area = cv2.contourArea(contour)
        perimeter = cv2.arcLength(contour, True)
        approx = cv2.approxPolyDP(contour, 0.025 * perimeter, True)
        # solidity=轮廓面积/凸包面积；箭头凹口使其小于实心凸形状。
        hull_area = cv2.contourArea(cv2.convexHull(contour))
        solidity = area / max(hull_area, 1.0)
        if not 5 <= len(approx) <= 12 or not 0.45 <= solidity <= 0.90:
            continue
        # PCA 第一特征向量是箭头长轴，第二特征向量是横向轴。
        pts = contour[:, 0, :].astype(np.float32)
        mean, eigenvectors = cv2.PCACompute(pts, mean=None, maxComponents=2)
        axis = eigenvectors[0]
        projection = (pts - mean[0]) @ axis
        span = float(np.ptp(projection))
        if span < 1:
            continue
        cross = (pts - mean[0]) @ eigenvectors[1]
        # 分别取长轴前后 22% 的轮廓点并比较横向宽度。
        lo = cross[projection < np.min(projection) + 0.22 * span]
        hi = cross[projection > np.max(projection) - 0.22 * span]
        lo_width = float(np.ptp(lo)) if len(lo) > 1 else 0.0
        hi_width = float(np.ptp(hi)) if len(hi) > 1 else 0.0
        # 箭头尖端逐渐收窄，因此把 PCA 轴方向统一指向更窄的一端。
        direction = axis if hi_width < lo_width else -axis
        angle = math.degrees(math.atan2(float(direction[0]), float(-direction[1])))
        asymmetry = abs(hi_width - lo_width) / max(hi_width, lo_width, 1.0)
        if asymmetry < 0.15:
            continue
        score = min(1.0, 0.55 + 0.25 * (1 - solidity) + 0.4 * asymmetry)
        candidate = Detection('black_arrow', score, *_geometry(contour, bgr.shape),
                              angle=angle, contour=contour)
        if best is None or area > cv2.contourArea(best.contour):
            best = candidate
    return best, mask


def detect_line(bgr: np.ndarray, value_min=160, min_area=800.0, roi_top=0.35,
                layers=5, saturation_max=80):
    """分层识别画面下部的白色引导线，返回综合横向误差和航向角。

    ROI 被均分成若干水平层，每层使用白线像素的质心确定线的位置。越靠近
    AUV 的下方层权重越高，所有有效层的横向位置加权平均后写入 ``center_x``：
    图像中心为 0，左侧为负，右侧为正。再用各层中心拟合直线得到 ``angle``。
    """
    h, w = bgr.shape[:2]
    layers = max(2, int(layers))
    y0 = min(max(int(h * roi_top), 0), h - 1)
    mask = white_mask(bgr[y0:, :], value_min, saturation_max)
    best = None
    best_rank = None
    for contour in _contours(mask, min_area):
        rect = cv2.minAreaRect(contour)
        rw, rh = rect[1]
        # 引导线必须明显细长，短粗轮廓更可能是方块或环境阴影。
        elongation = max(rw, rh) / max(min(rw, rh), 1.0)
        if elongation < 2.2:
            continue

        # 只在当前候选轮廓内逐层求质心，避免其他白色目标拉偏误差。
        candidate_mask = np.zeros_like(mask)
        cv2.drawContours(candidate_mask, [contour], -1, 255, cv2.FILLED)
        layer_centers = []
        roi_h = mask.shape[0]
        boundaries = np.linspace(0, roi_h, layers + 1, dtype=int)
        for layer_y0, layer_y1 in zip(boundaries[:-1], boundaries[1:]):
            ys, xs = np.nonzero(candidate_mask[layer_y0:layer_y1])
            if len(xs) < 5:
                continue
            layer_centers.append((float(np.mean(xs)),
                                  float(layer_y0 + np.mean(ys) + y0)))

        # 至少两个层中心才能同时可靠计算位置误差和方向。
        if len(layer_centers) < 2:
            continue
        points = np.asarray(layer_centers, np.float32).reshape(-1, 1, 2)
        vx, vy, _x, _y = map(float, cv2.fitLine(
            points, cv2.DIST_L2, 0, 0.01, 0.01).reshape(-1))
        if vy > 0:  # 统一令切向量指向图像上方，防止同一直线角度跳变 180°。
            vx, vy = -vx, -vy
        angle = math.degrees(math.atan2(vx, -vy))

        # 下方近场层对当前转向更重要，权重由 ROI 顶部的 1 线性增加到底部的 2。
        centers = np.asarray(layer_centers, np.float32)
        weights = 1.0 + (centers[:, 1] - y0) / max(h - y0, 1)
        normalized_x = (centers[:, 0] - w / 2) / (w / 2)
        error = float(np.clip(np.average(normalized_x, weights=weights), -1.0, 1.0))
        center_y = float(np.clip(np.average(
            (centers[:, 1] - h / 2) / (h / 2), weights=weights), -1.0, 1.0))

        # ROI 内轮廓的 y 坐标需还原到完整图像坐标系。
        contour_full = contour.copy()
        contour_full[:, 0, 1] += y0
        _cx, _cy, bw, bh = _geometry(contour_full, bgr.shape)
        coverage = len(layer_centers) / layers
        score = min(1.0, 0.45 + 0.35 * coverage + 0.04 * elongation)
        candidate = Detection(
            'guide_line', score, error, center_y, bw, bh, angle, contour_full,
            tuple(layer_centers))
        rank = (len(layer_centers), cv2.contourArea(contour))
        if best is None or rank > best_rank:
            best = candidate
            best_rank = rank
    # 返回与原图同尺寸的掩膜，方便离线显示和记录。
    full_mask = np.zeros((h, w), np.uint8)
    full_mask[y0:, :] = mask
    return best, full_mask

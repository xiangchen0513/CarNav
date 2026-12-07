import math

import numpy as np


def euler2rotm(theta):
    """
    将欧拉角转换为旋转矩阵
    theta: [rx, ry, rz] 弧度制
    """
    R_x = np.array(
        [
            [1, 0, 0],
            [0, math.cos(theta[0]), -math.sin(theta[0])],
            [0, math.sin(theta[0]), math.cos(theta[0])],
        ]
    )
    R_y = np.array(
        [
            [math.cos(theta[1]), 0, math.sin(theta[1])],
            [0, 1, 0],
            [-math.sin(theta[1]), 0, math.cos(theta[1])],
        ]
    )
    R_z = np.array(
        [
            [math.cos(theta[2]), -math.sin(theta[2]), 0],
            [math.sin(theta[2]), math.cos(theta[2]), 0],
            [0, 0, 1],
        ]
    )
    R = np.dot(R_z, np.dot(R_y, R_x))
    return R


def Cartesian2Homogeneous(Ola_pose):
    """
    将机械臂末端笛卡尔坐标转换为 4x4 齐次变换矩阵
    Ola_pose: [tx, ty, tz, rx, ry, rz]
    tx, ty, tz 单位为 mm，rx, ry, rz 单位为度
    """
    tx, ty, tz = Ola_pose[0], Ola_pose[1], Ola_pose[2]
    rx, ry, rz = Ola_pose[3], Ola_pose[4], Ola_pose[5]

    R = euler2rotm([rx / 180 * math.pi, ry / 180 * math.pi, rz / 180 * math.pi])
    T = np.array([[tx], [ty], [tz]])
    return np.vstack((np.column_stack([R, T * 0.001]), np.array([0, 0, 0, 1])))


def get_depth_at_bbox_center(depth_image, bbox, patch_size=5):
    """
    获取 bbox 中心点附近小区域的深度中位数，避免单点深度缺失导致误差
    depth_image: 深度图 (numpy array)
    bbox: [x1, y1, x2, y2]
    patch_size: 中心采样区域的大小
    返回: 深度值 (单位: m)，如果无效则返回 -1.0
    """
    x1, y1, x2, y2 = bbox
    cx = int((x1 + x2) / 2)
    cy = int((y1 + y2) / 2)

    half = patch_size // 2
    h, w = depth_image.shape

    x_start = max(cx - half, 0)
    x_end = min(cx + half + 1, w)
    y_start = max(cy - half, 0)
    y_end = min(cy + half + 1, h)

    patch = depth_image[y_start:y_end, x_start:x_end]
    valid = patch[patch > 0]

    if valid.size == 0:
        return -1.0
    return float(np.median(valid)) / 1000.0


def pixel_to_camera(cx, cy, depth, intrinsics):
    """
    将像素坐标和深度值转换为相机坐标系下的 3D 坐标
    """
    fx = intrinsics[0, 0]
    fy = intrinsics[1, 1]
    px = intrinsics[0, 2]
    py = intrinsics[1, 2]

    x = (cx - px) * depth / fx
    y = (cy - py) * depth / fy
    z = depth
    return [x, y, z]

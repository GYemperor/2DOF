"""
软件中间层模块：运动学逆解与坐标转换
功能：
  - 3D射线计算
  - 射线与半球交点求解
  - 球坐标到舵机角度的转换
"""

import numpy as np
from typing import Tuple, Optional

from PyQt6.QtGui import QVector4D


class GimbalKinematics:
    """软件中间层：运动学逆解与射线碰撞坐标转换模块"""
    
    def __init__(self, sphere_radius=4.0):
        self.radius = sphere_radius
        # 机械限幅：MG90S通常为0-180度
        self.PAN_MIN, self.PAN_MAX = 0, 180
        self.TILT_MIN, self.TILT_MAX = 0, 180
        
    def calculate_ray_direction(self, mouse_x: float, mouse_y: float, view_widget) -> Tuple[np.ndarray, np.ndarray]:
        """
        步骤一：利用pyqtgraph真实的投影/视图矩阵，将2D屏幕点反投影为3D射线

        直接使用 GLViewWidget 渲染时所用的 projectionMatrix 与 viewMatrix，
        对近/远裁剪面上的同一屏幕点做逆变换得到世界坐标射线，保证与画面像素级一致。

        Args:
            mouse_x: 鼠标X坐标（逻辑像素）
            mouse_y: 鼠标Y坐标（逻辑像素）
            view_widget: PyQtGraph GLViewWidget实例

        Returns:
            (ray_origin, ray_direction) - 射线起点（近裁剪面）和单位方向向量
        """
        width = view_widget.width()
        height = view_widget.height()

        # 1. 屏幕像素 -> 归一化设备坐标 (NDC)，Y轴向上为正
        ndc_x = (2.0 * mouse_x) / width - 1.0
        ndc_y = 1.0 - (2.0 * mouse_y) / height

        # 2. 取渲染真正使用的投影矩阵与视图矩阵，并求其逆
        viewport = view_widget.getViewport()
        full_matrix = view_widget.projectionMatrix(viewport, viewport) * view_widget.viewMatrix()
        inv_matrix, invertible = full_matrix.inverted()
        if not invertible:
            # 理论上不会发生；退化时返回一条指向原点的射线
            return np.zeros(3, dtype=np.float64), np.array([0, 0, -1], dtype=np.float64)

        # 3. 反投影近裁剪面(z=-1)与远裁剪面(z=+1)上的同一屏幕点
        near = inv_matrix.map(QVector4D(ndc_x, ndc_y, -1.0, 1.0))
        far = inv_matrix.map(QVector4D(ndc_x, ndc_y, 1.0, 1.0))

        near_pt = np.array([near.x(), near.y(), near.z()], dtype=np.float64) / near.w()
        far_pt = np.array([far.x(), far.y(), far.z()], dtype=np.float64) / far.w()

        ray_origin = near_pt
        ray_direction = far_pt - near_pt
        ray_direction /= np.linalg.norm(ray_direction)

        return ray_origin, ray_direction

    def get_sphere_intersection(self, ray_origin: np.ndarray, ray_direction: np.ndarray) -> Optional[np.ndarray]:
        """
        步骤二：代入一元二次方程，求解空间射线与半球表面的交点
        
        Args:
            ray_origin: 射线起点（3D向量）
            ray_direction: 射线方向（3D单位向量）
            
        Returns:
            hit_point: 交点坐标 (X, Y, Z)，若无交点则返回None
        """
        # a = ray_dir . ray_dir = 1 (已归一化)
        # b = 2 * (ray_origin . ray_dir)
        # c = (ray_origin . ray_origin) - R^2
        b = 2.0 * np.dot(ray_origin, ray_direction)
        c = np.dot(ray_origin, ray_origin) - (self.radius ** 2)
        
        discriminant = b**2 - 4.0 * c
        
        if discriminant < 0:
            # 鼠标没有点中半球（点到了背景空白处）
            return None
            
        # 求解二次方程，取较小的值（即靠近相机的这面半球表面）
        t = (-b - np.sqrt(discriminant)) / 2.0
        
        if t < 0:
            # 交点在相机背后，无效
            return None
            
        # 计算3D交点坐标
        hit_point = ray_origin + t * ray_direction
        
        # 边界约束：以 -X 为极轴的半球，只接受 X<=0 一侧（Y/Z 可正可负）
        if hit_point[0] > 0:
            # 近端交点落在 +X 半球，尝试取远端交点
            t = (-b + np.sqrt(discriminant)) / 2.0
            if t < 0:
                return None
            hit_point = ray_origin + t * ray_direction
            if hit_point[0] > 0:
                return None
            
        return hit_point

    def get_spherical_angles(self, x: float, y: float, z: float) -> Tuple[float, float]:
        """
        由3D交点求真实球面角（用于云台朝向可视化，非舵机限幅值）

        Returns:
            (azimuth_deg, elevation_deg)
            azimuth  : 水平方位角 [0, 360)，绕Z轴，+X为0°
            elevation: 俯仰仰角  [0, 90]，0°为水平，90°为正上方
        """
        azimuth = np.degrees(np.arctan2(y, x))
        if azimuth < 0:
            azimuth += 360.0

        horizontal = np.sqrt(x ** 2 + y ** 2)
        elevation = np.degrees(np.arctan2(z, horizontal))
        return azimuth, elevation

    def convert_coords_to_angles(self, x: float, y: float, z: float) -> Tuple[int, int]:
        """
        步骤三：将3D交点坐标逆解为两个MG90S舵机的机械转动角度 (0-180°)

        映射约定（GUI 坐标 -> 舵机角度）：
        - Pan (水平): +Y 方向 -> 0°，-Y 方向 -> 180°，即 pan = arccos(y / r)
        - Tilt (俯仰): +Z 方向 -> 0°，-Z 方向 -> 180°，即 tilt = arccos(z / r)
        """
        r = np.sqrt(x ** 2 + y ** 2 + z ** 2)
        if r <= 0:
            return int(np.clip(90, self.PAN_MIN, self.PAN_MAX)), int(np.clip(90, self.TILT_MIN, self.TILT_MAX))

        pan_deg = np.degrees(np.arccos(np.clip(y / r, -1.0, 1.0)))
        tilt_deg = np.degrees(np.arccos(np.clip(z / r, -1.0, 1.0)))

        pan_servo = int(np.clip(pan_deg, self.PAN_MIN, self.PAN_MAX))
        tilt_servo = int(np.clip(tilt_deg, self.TILT_MIN, self.TILT_MAX))

        return pan_servo, tilt_servo

import sys
import numpy as np
from colorsys import hsv_to_rgb

try:
    import cv2
except ImportError:  # 摄像头功能可选，缺少 opencv 时降级为纯色背景
    cv2 = None

from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QVBoxLayout, QHBoxLayout, QGridLayout,
    QWidget, QLabel, QTextEdit, QPushButton, QMessageBox
)
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QMatrix4x4, QImage, QPixmap, QSurfaceFormat, QAction, QActionGroup
import pyqtgraph.opengl as gl

try:
    from serial.tools import list_ports
except ImportError:  # pyserial 可选：缺失时串口菜单显示为空
    list_ports = None

from kinematics import GimbalKinematics
from dof_pwm import PurePythonPWMController


def enable_transparent_gl():
    """在创建 QApplication 前调用：为默认 OpenGL 表面开启 alpha 通道，使 3D 画布可透明"""
    fmt = QSurfaceFormat.defaultFormat()
    fmt.setAlphaBufferSize(8)
    QSurfaceFormat.setDefaultFormat(fmt)


class CameraGimbalGUI(QMainWindow):
    def __init__(self, camera_index: int = 0, serial_port: str = None, baudrate: int = 115200):
        super().__init__()
        self.setWindowTitle("2自由度舵机云台控制系统")
        self.resize(1200, 700)
        
        # 初始化中间层和底层模块（底层经 UART 115200 8N1 向执行器下发 PWM 指令）
        self.kinematics = GimbalKinematics(sphere_radius=4.0)
        self.pwm_controller = PurePythonPWMController(port=serial_port, baudrate=baudrate)

        # 摄像头相关
        self.camera_index = camera_index
        self.capture = None
        self.camera_timer = QTimer(self)
        self.camera_timer.timeout.connect(self._update_camera_frame)

        # 按钮控制直接维护舵机角度（单位：度，范围 0~180）
        # Pan(水平): 0°->+Y, 180°->-Y ; Tilt(俯仰): 0°->+Z, 180°->-Z
        self.current_pan = 90.0
        self.current_tilt = 90.0
        # 每点一次方向按钮，对应舵机固定转动 15°
        self.SERVO_STEP_DEG = 15.0
        
        # 用于存储半球网格的mesh items
        self.hemisphere_items = []
        self.current_hit_item = None
        # 高亮历史队列：最多保留2个，第3次点击时清除最早的高亮
        self.highlighted_items = []
        self.MAX_HIGHLIGHTS = 2
        
        # 用于显示射线和交点的调试对象
        self.debug_ray_item = None
        self.debug_point_item = None
        self.last_hit_points = []  # 存储最近的几个点击点

        # 云台/摄像头可视化对象（位于半球中心，随点击朝向目标点）
        self.sphere_radius = 4.0
        self.camera_lens = None    # 镜筒(锥体)，其尖端指向目标方向
        self.pointer_line = None   # 从中心指向点击点的朝向指示线

        # 初始化界面布局
        self.init_ui()
        # 创建菜单栏（含串口选择）
        self.init_menu_bar()
        # 绘制3D半球体
        self.draw_hemisphere()
        # 在球心创建2自由度摄像头云台模型
        self.create_camera_model()
        # 启动实时摄像头背景
        self.start_camera()

    def init_menu_bar(self):
        """创建菜单栏：串口 菜单支持扫描/选择/断开串口"""
        menubar = self.menuBar()
        self.serial_menu = menubar.addMenu("串口(&S)")
        self.port_action_group = QActionGroup(self)
        self.port_action_group.setExclusive(True)
        self._rebuild_serial_menu()

    def _rebuild_serial_menu(self):
        """（重新）填充串口菜单：列出可用端口 + 刷新/断开操作"""
        self.serial_menu.clear()
        # 清空旧的端口动作分组
        for act in self.port_action_group.actions():
            self.port_action_group.removeAction(act)

        ports = []
        if list_ports is not None:
            ports = [p.device for p in list_ports.comports()]

        if ports:
            for dev in ports:
                act = QAction(dev, self, checkable=True)
                if dev == self.pwm_controller.port:
                    act.setChecked(True)
                act.triggered.connect(lambda _checked, d=dev: self.on_select_serial_port(d))
                self.port_action_group.addAction(act)
                self.serial_menu.addAction(act)
        else:
            empty = QAction("（未检测到串口）", self)
            empty.setEnabled(False)
            self.serial_menu.addAction(empty)

        self.serial_menu.addSeparator()
        refresh_act = QAction("刷新端口列表", self)
        refresh_act.triggered.connect(self._rebuild_serial_menu)
        self.serial_menu.addAction(refresh_act)

        disconnect_act = QAction("断开串口", self)
        disconnect_act.setEnabled(self.pwm_controller.ser is not None)
        disconnect_act.triggered.connect(self.on_disconnect_serial)
        self.serial_menu.addAction(disconnect_act)

    def on_select_serial_port(self, device: str):
        """切换到所选串口：先关闭当前串口再打开新串口"""
        if device == self.pwm_controller.port and self.pwm_controller.ser is not None:
            self._log_message(f"[串口] {device} 已连接")
            return
        self.pwm_controller.close_serial()
        ok = self.pwm_controller.open_serial(device, self.pwm_controller.baudrate)
        if ok:
            self._log_message(f"[串口] 已连接 {device} @ {self.pwm_controller.baudrate} 8N1")
        else:
            self._log_message(f"[串口] 连接 {device} 失败，改为模拟输出")
            QMessageBox.warning(self, "串口连接失败",
                                f"无法打开串口 {device}，请检查端口是否被占用。")
        self._rebuild_serial_menu()

    def on_disconnect_serial(self):
        """断开当前串口，回到模拟输出模式"""
        if self.pwm_controller.ser is not None:
            self.pwm_controller.close_serial()
            self._log_message("[串口] 已断开，切换为模拟输出")
        self.pwm_controller.port = None
        self._rebuild_serial_menu()

    def init_ui(self):
        """初始化整体UI布局：摄像头画面铺满背景，控制面板悬浮于右上角"""
        main_widget = QWidget()
        self.setCentralWidget(main_widget)

        # ---- 背景层：摄像头实时画面，铺满整个窗口 ----
        self.camera_bg = QLabel(main_widget)
        self.camera_bg.setStyleSheet("background-color: #101014;")
        self.camera_bg.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.camera_bg.setText("正在启动摄像头...")
        self.camera_bg.lower()

        # ---- 悬浮层：球形坐标控制面板（右上角） ----
        self.overlay = QWidget(main_widget)
        self.overlay.setStyleSheet(
            "background-color: rgba(20, 22, 30, 90); border-radius: 10px;"
        )
        overlay_layout = QVBoxLayout(self.overlay)
        overlay_layout.setContentsMargins(10, 10, 10, 10)

        title_label = QLabel("球形坐标控制")
        title_label.setStyleSheet("color: #ffffff; font-weight: bold; font-size: 14px;")
        overlay_layout.addWidget(title_label)

        # 3D 球形坐标画布（透明背景以透出摄像头画面）
        # 需要带 alpha 通道的 OpenGL 帧缓冲 + 半透明窗口属性，否则背景显示为纯黑
        gl_format = QSurfaceFormat.defaultFormat()
        gl_format.setAlphaBufferSize(8)
        self.gl_view = gl.GLViewWidget()
        self.gl_view.setFormat(gl_format)
        self.gl_view.setAttribute(Qt.WidgetAttribute.WA_AlwaysStackOnTop, True)
        self.gl_view.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground, True)
        self.gl_view.setAttribute(Qt.WidgetAttribute.WA_NoSystemBackground, True)
        self.gl_view.setFixedSize(320, 320)
        self.gl_view.setBackgroundColor((0, 0, 0, 0))
        # 初始视角：X 正朝右、Y 正朝里、Z 正朝上（相机位于 +Y 侧朝 -Y 方向观察）
        self.gl_view.setCameraPosition(distance=15, elevation=20, azimuth=-90)
        grid = gl.GLGridItem()
        grid.scale(1, 1, 1)
        self.gl_view.addItem(grid)

        # 坐标轴：X红 / Y绿 / Z蓝，带端点文字标签，便于分辨方位
        axis_len = 6.0
        axis_specs = [
            (np.array([[0, 0, 0], [axis_len, 0, 0]]), (1.0, 0.25, 0.25, 1.0), 'X'),
            (np.array([[0, 0, 0], [0, axis_len, 0]]), (0.2, 0.9, 0.3, 1.0), 'Y'),
            (np.array([[0, 0, 0], [0, 0, axis_len]]), (0.35, 0.6, 1.0, 1.0), 'Z'),
        ]
        for pts, color, label in axis_specs:
            line = gl.GLLinePlotItem(pos=pts.astype(np.float32), color=color, width=2, antialias=True)
            self.gl_view.addItem(line)
            txt = gl.GLTextItem(pos=pts[1] * 1.05, text=label,
                                color=tuple(int(c * 255) for c in color))
            self.gl_view.addItem(txt)

        # 覆写鼠标点击事件以捕获 3D 空间交互
        self.gl_view.mousePressEvent = self.on_sphere_click
        overlay_layout.addWidget(self.gl_view)

        # ---- 方向控制按钮（上 / 左 复位 右 / 下） ----
        overlay_layout.addLayout(self._build_direction_buttons())

        # 数据状态看板
        self.status_panel = QLabel(
            "<b>当前姿态:</b><br>"
            "水平角 (Pan): -- °<br>"
            "俯仰角 (Tilt): -- °<br>"
            "点击坐标: X: --, Y: --, Z: --"
        )
        self.status_panel.setStyleSheet(
            "color: #ffffff; font-size: 12px; background-color: rgba(0,0,0,120); "
            "padding: 6px; border-radius: 5px;"
        )
        overlay_layout.addWidget(self.status_panel)

        # 模拟串口日志输出
        self.log_output = QTextEdit()
        self.log_output.setReadOnly(True)
        self.log_output.setFixedHeight(120)
        self.log_output.setStyleSheet(
            "background-color: rgba(10,10,10,200); color: #00ff00; font-family: Consolas;"
        )
        overlay_layout.addWidget(self.log_output)

        self.overlay.adjustSize()

    def _build_direction_buttons(self) -> QGridLayout:
        """构建方向控制按钮布局：向上 / 向左 复位 向右 / 向下"""
        grid = QGridLayout()
        grid.setSpacing(4)
        btn_style = (
            "QPushButton { color: #ffffff; background-color: rgba(60,120,200,220); "
            "border: none; border-radius: 6px; padding: 8px; font-size: 13px; } "
            "QPushButton:hover { background-color: rgba(80,150,240,240); } "
            "QPushButton:pressed { background-color: rgba(40,90,160,240); }"
        )
        reset_style = btn_style.replace("60,120,200", "200,90,60").replace(
            "80,150,240", "230,120,80").replace("40,90,160", "160,60,40")

        buttons = [
            ("↑ 向上", 0, 1, "up", btn_style),
            ("← 向左", 1, 0, "left", btn_style),
            ("复位", 1, 1, "reset", reset_style),
            ("→ 向右", 1, 2, "right", btn_style),
            ("↓ 向下", 2, 1, "down", btn_style),
        ]
        for text, row, col, direction, style in buttons:
            btn = QPushButton(text)
            btn.setStyleSheet(style)
            btn.clicked.connect(lambda _checked, d=direction: self.on_direction_button(d))
            grid.addWidget(btn, row, col)
        return grid

    def resizeEvent(self, event):
        """窗口尺寸变化时，摄像头背景铺满、控制面板锚定左上角"""
        super().resizeEvent(event)
        central = self.centralWidget()
        if central is None:
            return
        w, h = central.width(), central.height()
        if hasattr(self, "camera_bg"):
            self.camera_bg.setGeometry(0, 0, w, h)
        if hasattr(self, "overlay"):
            self.overlay.adjustSize()
            margin = 12
            self.overlay.move(margin, margin)
            self.overlay.raise_()

    def draw_hemisphere(self):
        """生成并绘制朝向X负方向的半球体网格，分割成多个彩色区域 (X≤0, Y/Z 可正可负)"""
        rows, cols = 4, 8  # 4x8 = 32个区域，更大的区块
        radius = 4.0

        # 以 -X 轴为极轴：phi 为与 -X 轴的夹角，theta 绕 -X 轴旋转
        phi = np.linspace(0, np.pi / 2, rows)      # 距极轴(-X)的角度
        theta = np.linspace(0, 2 * np.pi, cols)    # 绕 -X 轴的方位角
        
        phi, theta = np.meshgrid(phi, theta)

        # 球坐标转直角坐标：极点在 -X，赤道处 X=0，Y/Z 张成圆盘 (可正可负)
        x = -radius * np.cos(phi)
        y = radius * np.sin(phi) * np.cos(theta)
        z = radius * np.sin(phi) * np.sin(theta)

        # 为每个小区域单独创建mesh，这样可以独立改变颜色
        for i in range(cols - 1):
            for j in range(rows - 1):
                # 获取这个小四边形的四个顶点
                v0 = np.array([x[i, j], y[i, j], z[i, j]])
                v1 = np.array([x[i + 1, j], y[i + 1, j], z[i + 1, j]])
                v2 = np.array([x[i, j + 1], y[i, j + 1], z[i, j + 1]])
                v3 = np.array([x[i + 1, j + 1], y[i + 1, j + 1], z[i + 1, j + 1]])
                
                # 创建顶点和面
                verts = np.array([v0, v1, v2, v3], dtype=np.float32)
                faces = np.array([[0, 1, 2], [1, 3, 2]], dtype=np.uint32)
                
                # 创建这个小区域的mesh
                md = gl.MeshData(vertexes=verts, faces=faces)
                
                # 使用基于位置的颜色渐变
                hue = (i / (cols - 1))  # 基于方位角的颜色
                saturation = 0.5 + 0.5 * (j / (rows - 1))  # 基于仰角的饱和度
                
                # 转换HSV到RGB
                r, g, b = hsv_to_rgb(hue, saturation, 0.8)
                
                # 创建mesh item
                mesh = gl.GLMeshItem(
                    meshdata=md,
                    drawEdges=True,
                    drawFaces=True,
                    edgeColor=(0.3, 0.3, 0.3, 1.0),
                    faceColor=(r, g, b, 0.7)  # 透明度0.7
                )
                
                # 存储网格item和其对应的坐标信息
                mesh.region_info = {
                    'i': i, 'j': j,
                    'center_x': (v0[0] + v1[0] + v2[0] + v3[0]) / 4,
                    'center_y': (v0[1] + v1[1] + v2[1] + v3[1]) / 4,
                    'center_z': (v0[2] + v1[2] + v2[2] + v3[2]) / 4,
                    'original_color': (r, g, b, 0.7)
                }
                
                self.gl_view.addItem(mesh)
                self.hemisphere_items.append(mesh)

    def create_camera_model(self):
        """在半球中心创建一个2自由度摄像头云台模型（机身 + 镜筒），可随点击朝向目标点"""
        # 云台机身：中心一个深灰色小球，作为静态底座
        body_md = gl.MeshData.sphere(rows=12, cols=12, radius=0.4)
        body = gl.GLMeshItem(meshdata=body_md, color=(0.25, 0.25, 0.28, 1.0),
                             smooth=True, drawEdges=False)
        self.gl_view.addItem(body)

        # 摄像头镜筒：一个圆锥，本地坐标沿 +Z 生长，尖端即为“镜头视线”方向
        # 尖端保留极小半径，避免退化法线导致的除零警告
        lens_md = gl.MeshData.cylinder(rows=12, cols=24, radius=[0.28, 0.02], length=1.6)
        self.camera_lens = gl.GLMeshItem(meshdata=lens_md, color=(0.1, 0.7, 1.0, 1.0),
                                         smooth=True, drawEdges=False)
        self.gl_view.addItem(self.camera_lens)

        # 从中心指向目标点的朝向指示线
        self.pointer_line = gl.GLLinePlotItem(
            pos=np.array([[0, 0, 0], [0, 0, self.sphere_radius]], dtype=np.float32),
            color=(1.0, 0.8, 0.0, 1.0), width=3, antialias=True)
        self.gl_view.addItem(self.pointer_line)

        # 默认朝向半球极轴方向（-X），等待用户点击
        self._update_camera(np.array([-self.sphere_radius, 0.0, 0.0], dtype=np.float64))

    def _update_camera(self, hit_point: np.ndarray):
        """让摄像头镜筒旋转，使其视线（本地+Z）对准点击的目标点"""
        direction = np.asarray(hit_point, dtype=np.float64)
        norm = np.linalg.norm(direction)
        if norm < 1e-9:
            return
        direction = direction / norm

        # 构建正交基：本地 +Z -> direction；参考上向量避免与视线共线
        up_ref = np.array([0.0, 0.0, 1.0])
        if abs(np.dot(direction, up_ref)) > 0.999:
            up_ref = np.array([1.0, 0.0, 0.0])
        x_axis = np.cross(up_ref, direction)
        x_axis /= np.linalg.norm(x_axis)
        y_axis = np.cross(direction, x_axis)

        # 列向量为局部坐标基的世界表示（局部 X/Y/Z -> x_axis/y_axis/direction）
        m = QMatrix4x4(
            x_axis[0], y_axis[0], direction[0], 0.0,
            x_axis[1], y_axis[1], direction[1], 0.0,
            x_axis[2], y_axis[2], direction[2], 0.0,
            0.0, 0.0, 0.0, 1.0,
        )
        self.camera_lens.setTransform(m)

        # 更新朝向指示线，从中心延伸到球面目标点
        tip = direction * self.sphere_radius
        self.pointer_line.setData(pos=np.array([[0, 0, 0], tip], dtype=np.float32))

    # ==================== 摄像头背景 ====================
    def start_camera(self):
        """打开摄像头并启动定时刷新，将画面作为 GUI 背景"""
        if cv2 is None:
            self.camera_bg.setText("未安装 OpenCV，无法显示摄像头画面\n请执行: pip install opencv-python")
            self._log_message("[摄像头] 缺少 opencv-python，使用纯色背景")
            return

        self.capture = cv2.VideoCapture(self.camera_index, cv2.CAP_DSHOW)
        if not self.capture.isOpened():
            # 回退到默认后端再试一次
            self.capture = cv2.VideoCapture(self.camera_index)
        if not self.capture.isOpened():
            self.capture = None
            self.camera_bg.setText(f"无法打开摄像头 (index={self.camera_index})")
            self._log_message(f"[摄像头] 打开失败 (index={self.camera_index})")
            return

        # 主动请求较高分辨率，避免默认低分辨率导致可见范围偏小
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        actual_w = int(self.capture.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT))

        self.camera_timer.start(30)  # ~33 FPS
        self._log_message(f"[摄像头] 已启动 (index={self.camera_index}, {actual_w}x{actual_h})")

    def _update_camera_frame(self):
        """定时读取一帧摄像头图像并铺满背景标签"""
        if self.capture is None:
            return
        ok, frame = self.capture.read()
        if not ok or frame is None:
            return

        frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, ch = frame.shape
        image = QImage(frame.data, w, h, ch * w, QImage.Format.Format_RGB888)
        # KeepAspectRatio：完整显示整帧画面不裁剪（可能出现黑边），保留原生相机的可见范围
        pixmap = QPixmap.fromImage(image).scaled(
            self.camera_bg.size(),
            Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.SmoothTransformation,
        )
        self.camera_bg.setPixmap(pixmap)

    def closeEvent(self, event):
        """窗口关闭时释放摄像头与串口资源"""
        self.camera_timer.stop()
        if self.capture is not None:
            self.capture.release()
            self.capture = None
        self.pwm_controller.close_serial()
        super().closeEvent(event)

    # ==================== 方向按钮控制 ====================
    def on_direction_button(self, direction: str):
        """方向按钮：直接对舵机角度做固定 15° 步进；复位回到两轴 90° 居中"""
        step = self.SERVO_STEP_DEG
        if direction == "reset":
            self.current_pan = 90.0
            self.current_tilt = 90.0
            self._log_message("[按钮] 复位 -> Pan 90°, Tilt 90°")
        elif direction == "left":
            # +Y 方向为 0°，向左减小 Pan
            self.current_pan = max(0.0, self.current_pan - step)
        elif direction == "right":
            self.current_pan = min(180.0, self.current_pan + step)
        elif direction == "up":
            # +Z 方向为 0°，向上减小 Tilt
            self.current_tilt = max(0.0, self.current_tilt - step)
        elif direction == "down":
            self.current_tilt = min(180.0, self.current_tilt + step)
        else:
            return

        self._apply_orientation(self.current_pan, self.current_tilt)

    def _apply_orientation(self, pan_deg: float, tilt_deg: float):
        """由舵机角度反算球面交点，驱动可视化并走完整数据流（-X 半球）

        映射: y = r*cos(pan) (0°->+Y,180°->-Y); z = r*cos(tilt) (0°->+Z,180°->-Z)
        x 取 -X 半球: x = -sqrt(max(0, r^2 - y^2 - z^2))
        """
        r = self.sphere_radius
        y = r * np.cos(np.radians(pan_deg))
        z = r * np.cos(np.radians(tilt_deg))
        x = -np.sqrt(max(0.0, r ** 2 - y ** 2 - z ** 2))

        hit_point = np.array([x, y, z], dtype=np.float64)
        self._update_camera(hit_point)

        pan_angle = int(np.clip(round(pan_deg), 0, 180))
        tilt_angle = int(np.clip(round(tilt_deg), 0, 180))
        cmd_frame = f"$CMD,{pan_angle},{tilt_angle}\n"
        pwm_result = self.pwm_controller.decode_and_execute(cmd_frame)

        self._update_status_panel(x, y, z, pan_angle, tilt_angle)
        self._log_message(
            f"[舵机] 角度 - Pan(水平): {pan_angle}°, Tilt(俯仰): {tilt_angle}°"
        )
        self._log_message(f"[中间层] 协议帧 -> {cmd_frame.strip()}")
        if pwm_result:
            self._log_message(
                f"[底层] Pan PWM: {pwm_result['pan']['pulse_width_us']}us | "
                f"Tilt PWM: {pwm_result['tilt']['pulse_width_us']}us"
            )
            pan_uart = pwm_result['pan']['uart_frame'] or "(未变化)"
            tilt_uart = pwm_result['tilt']['uart_frame'] or "(未变化)"
            self._log_message(f"[UART] {pan_uart} | {tilt_uart}")

        self._highlight_region(x, y, z)
        self._visualize_hit_point(x, y, z)

    # 重写鼠标点击槽函数
    def on_sphere_click(self, event):
        """处理鼠标点击事件，完整的数据流处理：GUI -> 中间层 -> 底层"""
        if event.button() == Qt.MouseButton.LeftButton:
            pos = event.pos()
            
            try:
                # ===== 上层应用：捕获3D交互 =====
                # 1. 调用中间层算法：转换为 3D 射线
                ray_origin, ray_dir = self.kinematics.calculate_ray_direction(pos.x(), pos.y(), self.gl_view)
                
                # 调试信息：显示射线信息
                self._log_message(f"[调试] 鼠标屏幕坐标: ({pos.x()}, {pos.y()})")
                self._log_message(f"[调试] 视口尺寸: {self.gl_view.width()} x {self.gl_view.height()}")
                self._log_message(f"[调试] 相机位置参数: {self.gl_view.cameraPosition()}")
                self._log_message(f"[调试] 射线原点: ({ray_origin[0]:.2f}, {ray_origin[1]:.2f}, {ray_origin[2]:.2f})")
                self._log_message(f"[调试] 射线方向: ({ray_dir[0]:.2f}, {ray_dir[1]:.2f}, {ray_dir[2]:.2f})")
                
                # 2. 调用中间层算法：求取与半球的精准交点
                hit_point = self.kinematics.get_sphere_intersection(ray_origin, ray_dir)
                
                if hit_point is not None:
                    hx, hy, hz = hit_point[0], hit_point[1], hit_point[2]
                    
                    # 调试信息：显示交点
                    self._log_message(f"[调试] 交点坐标: ({hx:.2f}, {hy:.2f}, {hz:.2f})")
                    
                    # 计算交点到原点的距离
                    dist = np.sqrt(hx**2 + hy**2 + hz**2)
                    self._log_message(f"[调试] 交点距离原点: {dist:.2f}")
                    
                    # 3. 调用中间层算法：逆解计算出真实的舵机物理控制角度
                    pan_angle, tilt_angle = self.kinematics.convert_coords_to_angles(hx, hy, hz)

                    # 同步方向按钮的当前舵机角度，使后续步进从点击点继续
                    self.current_pan = float(np.clip(pan_angle, 0.0, 180.0))
                    self.current_tilt = float(np.clip(tilt_angle, 0.0, 180.0))

                    # ===== 直接驱动舵机与可视化 =====
                    self._apply_orientation(self.current_pan, self.current_tilt)

                    # ===== 区域高亮 =====
                    self._highlight_region(hx, hy, hz)
                else:
                    self._log_message("[调试] 没有找到交点，点击在背景上")
                    
            except Exception as e:
                self._log_message(f"[错误] {type(e).__name__}: {str(e)}")
                import traceback
                self._log_message(f"[错误] {traceback.format_exc()}")
                
        gl.GLViewWidget.mousePressEvent(self.gl_view, event)
    
    def _highlight_region(self, x, y, z):
        """根据点击的坐标高亮对应的区域（以 -X 轴为极轴的半球）"""
        # 将交点转换为球坐标
        r = np.sqrt(x**2 + y**2 + z**2)
        
        # 方位角 (azimuth) - 绕 -X 轴，在 YZ 平面的投影
        azimuth = np.arctan2(z, y)  # 范围 [-π, π]
        if azimuth < 0:
            azimuth += 2 * np.pi  # 转换为 [0, 2π]
        
        # 极角 (phi) - 与 -X 轴的夹角，范围 [0, π/2]
        elevation = np.arccos(-x / r) if r > 0 else 0
        
        # 日志信息
        self._log_message(f"[高亮] 球坐标 - 方位角: {np.degrees(azimuth):.1f}°, 极角: {np.degrees(elevation):.1f}°")
        
        # 根据球坐标找到对应的网格单元
        # 方位角范围 [0, 2π] -> 映射到 [0, 8)
        # 极角范围 [0, π/2] -> 映射到 [0, 4)
        # 网格由 cols/rows 个采样点构成，实际四边形索引范围为 [0, cols-2] / [0, rows-2]
        cols = 8
        rows = 4

        i = int((azimuth / (2 * np.pi)) * (cols - 1))
        i = min(max(i, 0), cols - 2)
        j = int((elevation / (np.pi / 2)) * (rows - 1))
        j = min(max(j, 0), rows - 2)
        
        self._log_message(f"[高亮] 计算得到网格索引: ({i}, {j})")
        
        # 找到匹配的网格项
        closest_item = None
        for item in self.hemisphere_items:
            region = item.region_info
            if region['i'] == i and region['j'] == j:
                closest_item = item
                break
        
        # 高亮处理：滞后窗口（最多2个），第3次点击清除第1次的区域
        if closest_item is None:
            return

        # 若该区域已在高亮队列中，先移除以便重新置于队尾（视为最新）
        if closest_item in self.highlighted_items:
            self.highlighted_items.remove(closest_item)
        else:
            closest_item.setColor((1.0, 0.8, 0.0, 0.9))  # 亮黄色高亮

        self.highlighted_items.append(closest_item)
        self.current_hit_item = closest_item

        # 超出上限时清除最早的高亮（第3次点击清除第1次区域）
        while len(self.highlighted_items) > self.MAX_HIGHLIGHTS:
            oldest = self.highlighted_items.pop(0)
            oldest.setColor(oldest.region_info['original_color'])
            self._log_message(f"[高亮] 清除最早高亮区域: ({oldest.region_info['i']}, {oldest.region_info['j']})")

        self._log_message(f"[区域] 点击区域索引: ({closest_item.region_info['i']}, {closest_item.region_info['j']})")
    
    def _update_status_panel(self, x, y, z, pan_angle, tilt_angle):
        """更新右侧状态面板显示"""
        self.status_panel.setText(
            f"<b>当前姿态:</b><br>"
            f"水平角 (Pan): <span style='color:blue;'>{pan_angle} °</span><br>"
            f"俯仰角 (Tilt): <span style='color:red;'>{tilt_angle} °</span><br><br>"
            f"<b>点击坐标 (X, Y, Z):</b><br>"
            f"X: {x:.2f}, Y: {y:.2f}, Z: {z:.2f}"
        )
    
    def _log_message(self, message: str):
        """向日志窗口添加消息"""
        self.log_output.append(message)
    
    def _visualize_hit_point(self, x, y, z):
        """在交点处绘制一个小球来可视化点击位置（只保留最新一个）"""
        # 移除上一个交点小球
        if self.debug_point_item is not None:
            self.gl_view.removeItem(self.debug_point_item)
            self.debug_point_item = None

        # 创建一个小球体来表示交点
        mesh_data = gl.MeshData.sphere(radius=0.2, rows=8, cols=8)
        sphere = gl.GLMeshItem(
            meshdata=mesh_data,
            color=(1, 0.5, 0, 1),  # 橙色
            drawEdges=True
        )
        # 移动球体到交点位置
        sphere.translate(x, y, z)
        self.gl_view.addItem(sphere)
        self.debug_point_item = sphere


if __name__ == "__main__":
    import argparse

    from config import COMM_CONFIG

    parser = argparse.ArgumentParser(description="2自由度舵机云台控制系统")
    parser.add_argument("--camera", type=int, default=0, help="摄像头设备索引 (默认 0)")
    parser.add_argument("--port", type=str, default=COMM_CONFIG.get("port"), help="UART 串口号 (如 COM3)，不填则用 config.py 中的配置")
    parser.add_argument("--baud", type=int, default=COMM_CONFIG.get("baudrate", 115200), help="UART 波特率 (默认取 config.py)")
    args, _ = parser.parse_known_args()

    enable_transparent_gl()
    app = QApplication(sys.argv)
    gui = CameraGimbalGUI(camera_index=args.camera, serial_port=args.port, baudrate=args.baud)
    gui.show()
    sys.exit(app.exec())

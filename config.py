"""
系统配置文件模板
将此文件中的参数按需修改，可自定义系统行为
"""

# ===== 舵机物理参数 =====
SERVO_CONFIG = {
    # MG90S 舵机规格
    "pwm_frequency_hz": 50,           # PWM频率 (Hz)
    "total_period_ms": 20.0,          # 周期 (ms) = 1000 / freq
    "min_pulse_width_ms": 0.5,        # 最小脉宽 (ms) 对应 0°
    "max_pulse_width_ms": 2.5,        # 最大脉宽 (ms) 对应 180°
    "angle_min": 0,                   # 机械最小角度
    "angle_max": 180,                 # 机械最大角度
}

# ===== 3D视口参数 =====
VIEWPORT_CONFIG = {
    "sphere_radius": 4.0,             # 半球半径
    "camera_distance": 15,            # 初始相机距离
    "camera_elevation": 30,           # 初始仰角 (度)
    "camera_azimuth": 45,             # 初始方位角 (度)
    "hemisphere_rows": 15,            # 半球网格行数
    "hemisphere_cols": 30,            # 半球网格列数
}

# ===== GUI参数 =====
GUI_CONFIG = {
    "window_title": "2自由度舵机云台控制系统",
    "window_width": 1200,
    "window_height": 700,
    "log_font_size": 11,
    "log_font_family": "Courier New",
}

# ===== 通信参数 =====
# port 为默认串口，启动时可用 --port 覆盖；设为 None 则默认仅模拟输出
COMM_CONFIG = {
    "protocol": "serial",             # 通信协议: serial, socket, etc
    "port": "COM9",                   # 串口号 (仅Windows)，不接硬件时设为 None
    "baudrate": 115200,               # 波特率
    "timeout": 1.0,                   # 超时时间 (秒)
}

# ===== 日志参数 =====
LOGGING_CONFIG = {
    "log_file": "gimbal_system.log",
    "log_level": "INFO",
    "max_log_size_mb": 10,            # 日志文件最大尺寸
}

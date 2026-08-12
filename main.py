"""
2自由度MG90S舵机云台控制系统 - 主程序入口
==================================================
系统架构：
  上层应用 (GUI) -> 中间层 (运动学) -> 底层 (PWM控制)

运行方式：
  python main.py
"""

import sys
import logging
from PyQt6.QtWidgets import QApplication

from dof_gui import CameraGimbalGUI, enable_transparent_gl
from config import COMM_CONFIG


# ===== 日志配置 =====
def setup_logging():
    """配置全局日志输出"""
    import sys
    
    # 创建处理器
    file_handler = logging.FileHandler('gimbal_system.log', encoding='utf-8')
    file_handler.setFormatter(logging.Formatter('%(asctime)s - %(name)s - %(levelname)s - %(message)s'))
    
    # StreamHandler 不支持 encoding 参数，使用默认编码
    stream_handler = logging.StreamHandler(sys.stdout)
    stream_handler.setFormatter(logging.Formatter('%(asctime)s - %(name)s - %(levelname)s - %(message)s'))
    
    # 配置根logger
    logger = logging.getLogger()
    logger.setLevel(logging.INFO)
    logger.addHandler(file_handler)
    logger.addHandler(stream_handler)
    
    return logger


def main():
    """系统主入口"""
    import argparse

    parser = argparse.ArgumentParser(description="2自由度MG90S舵机云台控制系统")
    parser.add_argument("--camera", type=int, default=0, help="摄像头设备索引 (默认 0)")
    # 默认从 config.py 的 COMM_CONFIG 读取，命令行参数可覆盖
    parser.add_argument("--port", type=str, default=COMM_CONFIG.get("port"), help="UART 串口号 (如 COM3)，不填则用 config.py 中的配置")
    parser.add_argument("--baud", type=int, default=COMM_CONFIG.get("baudrate", 115200), help="UART 波特率 (默认取 config.py)")
    args, _ = parser.parse_known_args()

    logger = setup_logging()
    
    try:
        logger.info("=" * 60)
        logger.info("启动 2自由度MG90S舵机云台控制系统")
        logger.info("=" * 60)
        
        # 创建PyQt应用（先开启透明 OpenGL 表面，使 3D 画布背景可透出摄像头）
        enable_transparent_gl()
        app = QApplication(sys.argv)
        
        # 创建并显示主窗口
        logger.info("初始化GUI界面...")
        gui = CameraGimbalGUI(camera_index=args.camera, serial_port=args.port, baudrate=args.baud)
        gui.show()
        
        logger.info("系统启动成功！")
        logger.info("鼠标操作说明:")
        logger.info("  - 左键点击半球表面：控制云台朝向该方位")
        logger.info("  - 右键拖动：调整视角")
        logger.info("  - 滚轮：缩放视图")
        
        # 启动事件循环
        sys.exit(app.exec())
        
    except ImportError as e:
        logger.error(f"模块导入失败: {e}")
        logger.error("请确保已安装所有依赖: pip install -r requirements.txt")
        sys.exit(1)
    except Exception as e:
        logger.error(f"系统启动失败: {type(e).__name__}: {e}", exc_info=True)
        sys.exit(1)


if __name__ == "__main__":
    main()

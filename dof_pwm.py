"""
软件底层模块：PWM控制命令生成与 UART 下发
功能：
  - 解析中间层协议帧
  - 角度转换为PWM脉宽
  - 通过 UART (115200 8N1) 向底层执行器发送 PWM 指令

UART 指令格式：
  P#<channel>-<pulse_us>    例如 P#1-500 表示 PWM 通道1、500 微秒脉宽
  通道1 = 水平舵机 (Pan)，通道2 = 垂直舵机 (Tilt)，均为 MG90S。
"""

import re
import time
from typing import Optional, Dict

try:
    import serial
except ImportError:  # pyserial 可选：缺失时降级为仅模拟输出
    serial = None

# UART PWM 通道分配
PWM_CHANNEL_PAN = 1    # 水平舵机
PWM_CHANNEL_TILT = 2   # 垂直舵机


class PurePythonPWMController:
    def __init__(self, port: Optional[str] = None, baudrate: int = 115200):
        """
        软件底层：解析中间层指令，按 MG90S 物理特性计算 PWM，并可经 UART 下发。

        Args:
            port: 串口号 (如 "COM3")。为 None 时不打开串口，仅模拟输出。
            baudrate: 波特率，默认 115200 (格式 8 N 1)。
        """
        # MG90S 舵机标准物理参数
        self.PWM_FREQ_HZ = 50          # 50Hz 刷新频率
        self.TOTAL_PERIOD_MS = 20.0    # 50Hz 对应的总周期为 20 毫秒 (1000ms / 50Hz)
        
        # 机械极限保护角度 (0° ~ 180°)
        self.ANGLE_MIN = 0
        self.ANGLE_MAX = 180
        
        # 预编译正则表达式，用于高效匹配与提取中间层数据包："$CMD,水平角度,俯仰角度"
        self.protocol_regex = re.compile(r"^\$CMD,(-?\d+),(-?\d+)")

        # UART 串口
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        # 两帧之间的间隔，避免下位机来不及处理第二帧 (秒)
        self.inter_frame_delay_s = 0.01
        # 上次已下发的角度，用于跳过未变化通道的重复发送 (None 表示尚未发送过)
        self.last_pan_angle: Optional[int] = None
        self.last_tilt_angle: Optional[int] = None
        if port:
            self.open_serial(port, baudrate)

    def open_serial(self, port: str, baudrate: int = 115200) -> bool:
        """打开 UART 串口 (8 数据位 / 无校验 / 1 停止位)。成功返回 True。"""
        if serial is None:
            print("[UART] 未安装 pyserial，无法打开串口，改为模拟输出。请执行: pip install pyserial")
            return False
        try:
            self.ser = serial.Serial(
                port=port,
                baudrate=baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=1.0,
            )
            self.port = port
            self.baudrate = baudrate
            print(f"[UART] 已打开串口 {port} @ {baudrate} 8N1")
            return True
        except Exception as e:
            self.ser = None
            print(f"[UART] 打开串口 {port} 失败: {e}，改为模拟输出")
            return False

    def close_serial(self):
        """关闭 UART 串口。"""
        if self.ser is not None:
            try:
                self.ser.close()
            finally:
                self.ser = None

    def _build_pwm_frame(self, channel: int, pulse_us: int) -> str:
        """构建 UART PWM 指令帧：P#<channel>-<pulse_us>"""
        return f"P#{channel}-{pulse_us}"

    def send_pwm(self, channel: int, pulse_us: int) -> str:
        """向指定通道发送 PWM 脉宽指令 (UART)，返回实际发送的帧文本。"""
        frame = self._build_pwm_frame(channel, pulse_us)
        if self.ser is not None:
            try:
                self.ser.write((frame + "\r\n").encode("ascii"))
            except Exception as e:
                print(f"[UART] 发送失败: {e}")
        else:
            print(f"[UART-模拟] -> {frame}")
        return frame

    def angle_to_pwm_commands(self, angle: int) -> Dict[str, float]:
        """
        【控制命令转换核心算法】
        依据 MG90S 物理规范，将机械角度转化为通用底层控制命令
        - 0°   -> 对应 0.5 ms 脉宽 (500 微秒)
        - 180° -> 对应 2.5 ms 脉宽 (2500 微秒)
        
        Args:
            angle: 舵机角度 (0-180度)
            
        Returns:
            dict: 包含脉宽(ms/us)和占空比(%)的控制参数
        """
        # 1. 计算高电平持续时间（毫秒）
        pulse_width_ms = 0.5 + (angle / 180.0) * 2.0
        
        # 2. 转换为微秒数 (很多底层芯片寄存器或通用驱动板使用微秒数作为控制单位)
        pulse_width_us = int(pulse_width_ms * 1000)
        
        # 3. 转换为百分比占空比 (Duty Cycle)，用于通用软件 PWM 定时器
        duty_cycle_percent = (pulse_width_ms / self.TOTAL_PERIOD_MS) * 100.0
        
        return {
            "pulse_width_ms": round(pulse_width_ms, 3),
            "pulse_width_us": pulse_width_us,
            "duty_cycle_percent": round(duty_cycle_percent, 2)
        }

    def decode_and_execute(self, middle_layer_data: str) -> Optional[Dict]:
        """
        【接收中间层数据流并解析】
        
        Args:
            middle_layer_data: 中间层下发的协议帧，例如 "$CMD,120,45\n"
            
        Returns:
            dict: 包含pan和tilt的PWM控制参数，若解析失败则返回None
        """
        # 清理首尾可能存在的换行符或空格
        raw_string = middle_layer_data.strip()
        
        # 1. 协议匹配验证
        match = self.protocol_regex.match(raw_string)
        if not match:
            print(f"[底层解析错误] 收到非法或不完整的干扰数据包: {repr(middle_layer_data)}")
            return None
            
        # 2. 提取并转换中间层下发的角度
        raw_pan = int(match.group(1))
        raw_tilt = int(match.group(2))
        
        # 3. 底层软件级安全限幅保护，强行将越界角度约束在机械范围内
        pan_angle = max(self.ANGLE_MIN, min(raw_pan, self.ANGLE_MAX))
        tilt_angle = max(self.ANGLE_MIN, min(raw_tilt, self.ANGLE_MAX))
        
        # 4. 生成 2 个 MG90S 的物理 PWM 控制指令
        pan_pwm_cmd = self.angle_to_pwm_commands(pan_angle)
        tilt_pwm_cmd = self.angle_to_pwm_commands(tilt_angle)

        # 5. 仅在角度变化时下发对应通道，减少无谓的串口流量
        pan_changed = pan_angle != self.last_pan_angle
        tilt_changed = tilt_angle != self.last_tilt_angle

        pan_frame = None
        tilt_frame = None
        if pan_changed:
            pan_frame = self.send_pwm(PWM_CHANNEL_PAN, pan_pwm_cmd["pulse_width_us"])
            self.last_pan_angle = pan_angle
        # 仅当两帧都要发时才需要帧间隔
        if pan_changed and tilt_changed and self.inter_frame_delay_s > 0:
            time.sleep(self.inter_frame_delay_s)
        if tilt_changed:
            tilt_frame = self.send_pwm(PWM_CHANNEL_TILT, tilt_pwm_cmd["pulse_width_us"])
            self.last_tilt_angle = tilt_angle

        pan_pwm_cmd["uart_frame"] = pan_frame
        tilt_pwm_cmd["uart_frame"] = tilt_frame

        # 6. 输出格式化的底层控制数据流
        print(f"\n[底层系统输出] 成功解析有效帧: {raw_string}")
        pan_info = f"UART: {pan_frame}" if pan_changed else "未变化, 跳过发送"
        tilt_info = f"UART: {tilt_frame}" if tilt_changed else "未变化, 跳过发送"
        print(f" ├─► 水平舵机 (Pan)  -> 目标角度: {pan_angle}° | 脉宽: {pan_pwm_cmd['pulse_width_us']} us | {pan_info}")
        print(f" └─► 俯仰舵机 (Tilt) -> 目标角度: {tilt_angle}° | 脉宽: {tilt_pwm_cmd['pulse_width_us']} us | {tilt_info}")
        
        return {
            "pan": pan_pwm_cmd,
            "tilt": tilt_pwm_cmd
        }


# ---- 独立运行测试（模拟中间层数据灌入） ----
if __name__ == "__main__":
    decoder = PurePythonPWMController()
    
    # 模拟中间层输出的各种典型数据流
    middle_layer_outputs = [
        "$CMD,90,90\n",    # 经典复位（平视正前方）
        "$CMD,0,180\n",    # 边界坐标状态
        "$CMD,120,45\n",   # 交互点击后的常规角度
        "$CMD,-45,210\n",  # 故意传入非法越界角度（测试限幅保护机制）
        "SYSTEM_ERR_999"   # 故意丢入垃圾乱码（测试协议拦截防崩溃机制）
    ]
    
    print("=== 开始纯 Python 底层 PWM 指令解析测试 ===")
    for data_frame in middle_layer_outputs:
        decoder.decode_and_execute(data_frame)

# 2-DOF MG90S Servo Gimbal Control System / 2 自由度 MG90S 舵机云台控制系统

**Language / 语言:** [English](#english) · [中文](#中文)

---

<a name="english"></a>

## English

### Overview

A Python-based 2-DOF (Pan/Tilt) servo gimbal control system that combines a **live camera background + interactive 3D hemisphere + UART servo control**. Aim the gimbal by clicking on a translucent 3D hemisphere overlaid on the camera feed, or by using the direction buttons. PWM commands are sent to the firmware (MG90S servos) over UART.

### Key Features

- **Camera background** — OpenCV captures the webcam; the live frame fills the window.
- **Transparent 3D layer** — a `pyqtgraph` OpenGL hemisphere floats over the camera feed (top-left, transparent background).
- **Direction buttons** — Up / Down / Left / Right / Reset; each click rotates the servo by a fixed **15°**.
- **UART communication** — `115200 8N1`, frame format `P#<channel>-<pulse_us>\r\n`.
- **No-hardware simulation** — with no serial port connected, it falls back to console simulation output for pure-software testing.
- **Serial menu** — a "串口 / Serial" menu bar lets you scan, select, or disconnect serial ports at runtime.

### Architecture

Three layers with a clear data flow:

```
Application Layer  — dof_gui.py   (camera background, 3D hemisphere, buttons, mouse events)
        │  (3D coords / servo angles)
        ▼
Middleware Layer   — kinematics.py (ray casting, hemisphere hit-test, coord→angle, $CMD framing)
        │  (protocol frame)
        ▼
Firmware Layer     — dof_pwm.py   (protocol parse, angle→PWM, UART output P#<ch>-<us>\r\n)
```

### Coordinate System

- Initial 3D view: **+X right, +Y into screen, +Z up**.
- The interactive hemisphere uses **-X as the polar axis** (X ≤ 0), i.e. the half facing the viewer; the entire Y–Z plane (including negative Z) is clickable.

### Servo Angle Mapping

| Servo | GUI direction | Angle | Formula |
|-------|---------------|-------|---------|
| Pan (channel 1)  | +Y        | **0°**   | `pan = arccos(y / r)` |
| Pan (channel 1)  | −Y        | **180°** | same |
| Tilt (channel 2) | +Z (up)   | **0°**   | `tilt = arccos(z / r)` |
| Tilt (channel 2) | −Z (down) | **180°** | same |

Direction buttons step the servo angle directly:

| Button | Effect |
|--------|--------|
| ← Left  | Pan −15° (min 0°) |
| → Right | Pan +15° (max 180°) |
| ↑ Up    | Tilt −15° (min 0°, toward +Z) |
| ↓ Down  | Tilt +15° (max 180°, toward −Z) |
| Reset   | Pan 90° / Tilt 90° (both axes centered) |

> Each button click rotates the servo by exactly **15°** (`SERVO_STEP_DEG = 15.0`).

### UART Protocol (Host → MCU)

| Parameter | Value |
|-----------|-------|
| Interface | UART (TTL) |
| Baud rate | 115200 |
| Data bits | 8 |
| Parity    | None |
| Stop bits | 1 |
| Flow ctrl | None |

Frame format:

```
P#<channel>-<pulse_us>\r\n
```

| Field | Meaning | Range |
|-------|---------|-------|
| `P#` | fixed header | — |
| `<channel>` | PWM channel | `1` = Pan, `2` = Tilt |
| `<pulse_us>` | pulse width in µs | `500`–`2500` (0°–180°) |
| `\r\n` | frame terminator | — |

- Pulse conversion (MG90S): `pulse_us = 500 + angle/180 × 2000` (0°→500, 90°→1500, 180°→2500).
- On each pose update the host sends channel 1 (Pan) then channel 2 (Tilt); unchanged channels are skipped, with a small inter-frame delay.
- Encoding is ASCII.

Internal frame (between GUI layers, **not** sent to hardware):

```
$CMD,<pan_deg>,<tilt_deg>\n
```

Parsed by regex `^\$CMD,(-?\d+),(-?\d+)`; malformed frames are dropped and logged.

### MCU Reference (Arduino)

```cpp
// Received line: P#1-1500
if (line.startsWith("P#")) {
    int dash    = line.indexOf('-');
    int channel = line.substring(2, dash).toInt();   // 1 or 2
    int pulse   = line.substring(dash + 1).toInt();   // microseconds
    pulse = constrain(pulse, 500, 2500);
    if (channel == 1)      panServo.writeMicroseconds(pulse);
    else if (channel == 2) tiltServo.writeMicroseconds(pulse);
}
```

### Project Layout

```
2DOF/
├── main.py           # Entry point (logging + CLI args)
├── dof_gui.py        # App layer: camera background + 3D hemisphere + buttons + serial menu
├── kinematics.py     # Middleware: ray/hit-test, coord→servo-angle mapping
├── dof_pwm.py        # Firmware layer: PWM conversion + UART output
├── config.py         # Configuration
├── test_system.py    # Unit tests
├── requirements.txt  # Dependencies
├── gimbal.spec       # PyInstaller build spec (single-file exe)
├── design.md         # Design notes
└── README.md         # This file
```

### Installation

Requirements: Python 3.8+ (repo ships a `venv_310` for Python 3.10).

```bash
cd 2DOF
pip install -r requirements.txt
```

Dependencies: `PyQt6` (GUI), `pyqtgraph` (3D/OpenGL), `PyOpenGL`, `opencv-python` (camera), `numpy`, `pyserial` (serial; optional — falls back to simulation if missing).

### Usage

```bash
# Pure software / simulated UART
python main.py

# Connect to real servos on a specific port
python main.py --port COM3 --baud 115200 --camera 0
```

| Arg | Default | Description |
|-----|---------|-------------|
| `--camera` | `0` | Camera device index |
| `--port` | from `config.py` | UART port (e.g. `COM3`); simulation if unset |
| `--baud` | `115200` | UART baud rate |

**Controls:** left-click the hemisphere to aim; direction buttons step 15°; right-drag to orbit the 3D view; scroll to zoom. The log panel shows middleware frames, PWM values, and `[UART]` frames. Use the **串口 / Serial** menu to pick a port at runtime.

### Configuration (`config.py`)

```python
COMM_CONFIG = {
    "port": "COM9",       # default serial port (set None for simulation-only)
    "baudrate": 115200,
    "timeout": 1.0,
}
```

### Testing

```bash
python test_system.py
```

Covers: PWM angle/pulse conversion, protocol parsing, clamp protection, and coord→angle mapping.

### Build a Standalone EXE

A PyInstaller spec is provided (single-file, unused heavy libs excluded):

```bash
cd 2DOF
python -m PyInstaller gimbal.spec --noconfirm
# Output: dist/2DOF舵机云台.exe
```

### Troubleshooting

| Issue | Fix |
|-------|-----|
| `ModuleNotFoundError` | `pip install -r requirements.txt` |
| Black camera screen | Check `--camera` index; make sure no other app uses the camera |
| Opaque hemisphere background | Needs alpha-capable OpenGL; the app enables a transparent surface before `QApplication` |
| Serial won't open | Verify `--port` and that the port is free; missing `pyserial` auto-simulates |
| Wrong servo angles | Verify the mapping and MG90S pulse range (some batches use 1000–2000 µs) |

---

<a name="中文"></a>

## 中文

### 项目简介

一个基于 Python 的 2 自由度舵机云台控制系统，集成 **实时摄像头背景 + 3D 半球交互 + UART 舵机控制**。用户可通过悬浮在摄像头画面上的 3D 半球点击，或方向按钮，来控制云台朝向，并通过 UART 将 PWM 指令下发给底层执行器（MG90S 舵机）。

### 核心特性

- **摄像头视觉背景**：使用 OpenCV 调用摄像头，实时画面铺满窗口作为背景。
- **透明 3D 交互层**：`pyqtgraph` OpenGL 半球悬浮于摄像头画面**左上角**，背景透明。
- **方向按钮控制**：向上 / 向下 / 向左 / 向右 / 复位，每点一次舵机**固定转动 15°**。
- **UART 通信**：`115200 8N1`，指令格式 `P#<通道>-<脉宽微秒>\r\n`。
- **无硬件模拟**：未接串口时自动降级为控制台模拟输出，便于纯软件调试。
- **串口菜单**：菜单栏「串口」可在运行时扫描、选择、断开串口。

### 系统架构

三层架构，数据流向清晰：

```
上层应用 (Application Layer) — dof_gui.py   （摄像头背景、3D 半球、方向按钮、鼠标事件）
        │  (3D 坐标 / 舵机角度)
        ▼
中间层 (Middleware Layer)   — kinematics.py （射线计算、半球碰撞、坐标→角度、$CMD 封装）
        │  (协议帧)
        ▼
底层执行器 (Firmware Layer) — dof_pwm.py   （协议解析、角度→PWM、UART 输出 P#<ch>-<us>\r\n）
```

### 坐标系与半球朝向

- 3D 视图初始朝向：**X 正朝右、Y 正朝里、Z 正朝上**。
- 半球以 **-X 为极轴**（X ≤ 0），即朝向观察者的一侧；整个 Y-Z 面均可点选（含 Z 为负的区域）。

### 舵机角度映射

| 舵机 | GUI 方向 | 舵机角度 | 公式 |
|------|---------|---------|------|
| 水平 Pan (通道 1) | +Y | **0°** | `pan = arccos(y / r)` |
| 水平 Pan (通道 1) | −Y | **180°** | 同上 |
| 俯仰 Tilt (通道 2) | +Z（朝上） | **0°** | `tilt = arccos(z / r)` |
| 俯仰 Tilt (通道 2) | −Z（朝下） | **180°** | 同上 |

方向按钮直接对舵机角度做步进：

| 按钮 | 效果 |
|------|------|
| ← 向左 | Pan −15°（下限 0°） |
| → 向右 | Pan +15°（上限 180°） |
| ↑ 向上 | Tilt −15°（下限 0°，趋向 +Z） |
| ↓ 向下 | Tilt +15°（上限 180°，趋向 −Z） |
| 复位 | Pan 90° / Tilt 90°（两轴居中） |

> 每点一次方向按钮，对应舵机**精确转动 15°**（`SERVO_STEP_DEG = 15.0`）。

### UART 通信协议（上位机 → 下位机）

| 参数 | 值 |
|------|----|
| 接口 | UART (TTL 串口) |
| 波特率 | 115200 |
| 数据位 | 8 |
| 校验位 | 无 (None) |
| 停止位 | 1 |
| 流控 | 无 |

指令帧格式：

```
P#<channel>-<pulse_us>\r\n
```

| 字段 | 含义 | 取值范围 |
|------|------|---------|
| `P#` | 帧头（固定） | — |
| `<channel>` | PWM 通道号 | `1` = 水平舵机 (Pan)，`2` = 垂直舵机 (Tilt) |
| `<pulse_us>` | PWM 脉宽（微秒） | `500` ~ `2500`（对应 0°~180°） |
| `\r\n` | 帧尾（回车换行） | — |

- 脉宽换算（MG90S）：`pulse_us = 500 + 角度/180 × 2000`（0°→500，90°→1500，180°→2500）。
- 每次姿态更新，上位机先发通道 1（水平）再发通道 2（俯仰）；未变化的通道会跳过，两帧间带小延时。
- 字符编码为 ASCII。

内部协议帧（GUI 各层之间，**不下发硬件**）：

```
$CMD,<pan_deg>,<tilt_deg>\n
```

解析正则：`^\$CMD,(-?\d+),(-?\d+)`；非法或不完整的帧将被丢弃并记录日志。

### 下位机参考实现（Arduino）

```cpp
// 收到一行: P#1-1500
if (line.startsWith("P#")) {
    int dash    = line.indexOf('-');
    int channel = line.substring(2, dash).toInt();   // 1 或 2
    int pulse   = line.substring(dash + 1).toInt();   // 微秒
    pulse = constrain(pulse, 500, 2500);
    if (channel == 1)      panServo.writeMicroseconds(pulse);
    else if (channel == 2) tiltServo.writeMicroseconds(pulse);
}
```

### 项目文件结构

```
2DOF/
├── main.py           # 系统主入口（日志 + CLI 参数）
├── dof_gui.py        # 上层：摄像头背景 + 3D 半球 + 方向按钮 + 串口菜单
├── kinematics.py     # 中间层：射线/碰撞/坐标→舵机角度映射
├── dof_pwm.py        # 底层：PWM 换算 + UART 输出
├── config.py         # 系统配置
├── test_system.py    # 单元测试
├── requirements.txt  # 依赖列表
├── gimbal.spec       # PyInstaller 打包配置（单文件 exe）
├── design.md         # 设计文档
└── README.md         # 本文件
```

### 依赖安装

前置条件：Python 3.8+（本仓库自带 `venv_310`，为 Python 3.10）。

```bash
cd 2DOF
pip install -r requirements.txt
```

依赖包：`PyQt6`（GUI）、`pyqtgraph`（3D/OpenGL）、`PyOpenGL`、`opencv-python`（摄像头）、`numpy`、`pyserial`（串口，可选；未安装则自动模拟）。

### 快速开始

```bash
# 纯软件 / 模拟 UART
python main.py

# 连接真实舵机，指定串口
python main.py --port COM3 --baud 115200 --camera 0
```

| 参数 | 默认值 | 说明 |
|------|-------|------|
| `--camera` | `0` | 摄像头设备索引 |
| `--port` | 取自 `config.py` | UART 串口号（如 `COM3`）；不填则模拟输出 |
| `--baud` | `115200` | UART 波特率 |

**GUI 操作：** 左键点击半球控制朝向；方向按钮每次 15° 步进；右键拖动调整 3D 视角；滚轮缩放。日志面板实时显示中间层协议帧、底层 PWM 与 `[UART]` 帧。可通过菜单栏「串口」在运行时选择端口。

### 配置说明（config.py）

```python
COMM_CONFIG = {
    "port": "COM9",       # 默认串口（设为 None 则仅模拟）
    "baudrate": 115200,
    "timeout": 1.0,
}
```

### 单元测试

```bash
python test_system.py
```

覆盖：PWM 角度/脉宽换算、协议解析、越界保护、坐标→角度映射。

### 打包为独立 EXE

已提供 PyInstaller 配置（单文件，已排除未使用的重型库）：

```bash
cd 2DOF
python -m PyInstaller gimbal.spec --noconfirm
# 产物: dist/2DOF舵机云台.exe
```

### 故障排除

| 问题 | 排查 |
|------|------|
| `ModuleNotFoundError` | `pip install -r requirements.txt` |
| 摄像头黑屏 | 确认 `--camera` 索引、其他程序未占用摄像头 |
| 半球背景不透明 | 需支持 alpha 的 OpenGL；程序已在 `QApplication` 前开启透明表面 |
| 串口打不开 | 检查 `--port` 是否正确、端口是否被占用；未装 `pyserial` 会自动模拟 |
| 舵机角度不对 | 核对映射约定与 MG90S 脉宽范围（部分批次为 1000–2000 µs） |

---

**Last updated / 最后更新**: 2026-08-12

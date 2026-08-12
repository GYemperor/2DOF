# 2自由度MG90S舵机云台摄像头系统设计方案

## 1. 原始需求描述 (User Requirement)
创建一个2自由度的mg90s舵机云台， 上面固定一个摄像头。实现通过控制舵机， 来实现摄像头朝向不同的角度。
软件系统包括三部分：
1. **上层应用**：是一个GUI界面，用半球来表示此系统中摄像头能朝向的方位。GUI界面可以交互，点击半球上任意一个区域，能下发指令控制舵机，使摄像头朝向这个方位。
2. **软件中间层**：用于解析界面交互或者显示与舵机姿态。
3. **软件底层**：是舵机姿态解析与控制，通过PWM控制两个舵机运动。

---

## 2. 系统整体框图 (System Diagram)

本系统采用“数据流驱动”架构，从用户在 GUI 层的交互（点击半球 / 方向按钮）开始，向下传递坐标或角度数据，最终转换为 UART 上的 PWM 指令帧。

> 📐 可编辑版图（draw.io）：[design/system_architecture.drawio](design/system_architecture.drawio)

```text
[ 用户交互: GUI 3D半球 + 方向按钮 + 摄像头背景 ]
       │  ▲ (鼠标点击坐标 / 按钮固定步进 / 当前姿态回显)
       ▼  │
[ 上层应用: dof_gui.py  (Python + PyQt6 + pyqtgraph + OpenCV) ]
       │  ▲ (内部帧 $CMD,pan,tilt\n)
       ▼  │
[ 中间层: kinematics.py  (射线/碰撞/坐标↔舵机角度) ]
       │  ▲ (舵机角度 0~180°)
       ▼  │
[ 底层: dof_pwm.py  (角度→PWM脉宽，UART 下发) ]
       │  ▲ (UART 帧 P#<channel>-<pulse_us>\r\n, 115200 8N1)
       ▼  │
[ 下位机固件: 微控制器 (如 ESP32 / Arduino) ]
       │
       ├─► [ PWM 通道1 ] ──► [ 水平舵机 (Pan) 0°~180° ] ──┐
       │                                                 ├─► [ 摄像头镜头 ]
       └─► [ PWM 通道2 ] ──► [ 俯仰舵机 (Tilt) 0°~180° ] ─┘
```

---

## 3. 坐标系与视图约定 (Coordinate System)

GUI 中的 3D 半球以 **-X 为极轴**（即半球位于 `X ≤ 0` 一侧，Y/Z 可正可负），
相机初始视角为 `azimuth=-90`，呈现效果为：

| 屏幕方向 | 坐标轴 |
|----------|--------|
| 向右 | **X 正** |
| 向里（远离观察者） | **Y 正** |
| 向上 | **Z 正** |

相机位于 **+Y 侧朝 -Y 方向观察**，半球开口朝向观察者。

---

## 4. 系统架构详细说明 (System Architecture)

### 4.1 上层应用 — `dof_gui.py` (GUI 表现层)
*   **摄像头背景**：使用 OpenCV (`cv2.VideoCapture`, CAP_DSHOW) 采集 1280×720 画面作为窗口背景，BGR→RGB→QImage→QPixmap，按比例填充。
*   **3D 半球叠加**：`GLViewWidget` 透明叠加在画面左上角（320×320），代表摄像头可朝向的方位空间。
*   **两种交互方式**：
    - **点击半球**：捕捉点击的 3D 坐标 `(X, Y, Z)`，经中间层逆解为舵机角度。
    - **方向按钮**：`左/右` 控制水平舵机、`上/下` 控制俯仰舵机，每次**固定步进 15°**；`复位` 回到 `Pan 90° / Tilt 90°`。程序直接跟踪舵机角度 `current_pan / current_tilt`，保证每次点击精确 15°。
*   **技术选型**：`Python 3.10` + `PyQt6` + `pyqtgraph`(OpenGL) + `OpenCV` + `numpy`；`pyserial` 可选（缺失时降级为控制台模拟）。

### 4.2 软件中间层 — `kinematics.py` (数据解析与转换层)
*   **射线反投影**：用 `GLViewWidget` 真实的投影/视图矩阵，将 2D 屏幕点反投影为 3D 世界射线（`calculate_ray_direction`）。
*   **射线与半球求交**：一元二次方程求解，取近端交点；若落在 `+X` 侧则尝试远端交点，仍不满足 `X ≤ 0` 则判定未命中（`get_sphere_intersection`）。
*   **坐标 → 舵机角度映射**（`convert_coords_to_angles`，基于 `arccos`）：
    - **水平舵机 (Pan)**：`pan = arccos(y / r)` ⇒ **+Y → 0°，-Y → 180°**
    - **俯仰舵机 (Tilt)**：`tilt = arccos(z / r)` ⇒ **+Z → 0°，-Z → 180°**
*   **限幅保护**：结果经 `np.clip(..., 0, 180)`，防止越界。

### 4.3 软件底层 — `dof_pwm.py` (硬件抽象与控制层)
*   **协议解析**：正则 `^\$CMD,(-?\d+),(-?\d+)` 解析中间层内部帧，提取水平/俯仰角度。
*   **角度 → PWM**：MG90S 使用 50Hz（20ms 周期）PWM，脉宽换算 `pulse_us = 500 + 角度/180 × 2000`（0.5ms~2.5ms 对应 0°~180°）。
*   **UART 下发**：将脉宽封装为 `P#<channel>-<pulse_us>\r\n`（通道1=水平、通道2=俯仰），经串口 `115200 8N1` 发送；无串口时打印 `[UART-模拟]`。

---

## 5. 软件架构图 (Software Architecture)

详细的软件模块划分与内部数据流向如下：

> 📐 可编辑版图（draw.io，含泳道与内部模块）：[design/software_architecture.drawio](design/software_architecture.drawio)

```text
┌────────────────────────────────────────────────────────────────────────┐
│                UPPER LAYER (dof_gui.py — Application GUI)                 │
│  ┌──────────────────────────┐  ┌───────────────┐  ┌──────────────────┐  │
│  │  3D Hemisphere Overlay   │  │ Direction Btns│  │  Camera Background│  │
│  │  (pyqtgraph GLViewWidget)│  │ (fixed 15°/tap)│  │  (OpenCV VideoCap)│  │
│  └────────────┬─────────────┘  └───────┬───────┘  └──────────────────┘  │
└───────────────┼──────────────────────── ┼──────────────────────────────┘
        (3D click coords)        (servo angle step)
                └───────────────┬──────────┘
                                ▼  内部帧 $CMD,pan,tilt\n
┌────────────────────────────────────────────────────────────────────────┐
│              MIDDLE LAYER (kinematics.py — Data Processing)               │
│  ┌──────────────────────────┐          ┌────────────────────────────┐   │
│  │ Ray / Sphere Intersection│          │ Coords → Servo Angles      │   │
│  │ (-X hemisphere, X<=0)    │ ───────► │ pan=arccos(y/r) tilt=arccos │   │
│  │                          │          │ (z/r), clip[0,180]          │   │
│  └──────────────────────────┘          └─────────────┬──────────────┘   │
└──────────────────────────────────────────────────────┼──────────────────┘
                                                        ▼ (servo angles 0~180°)
┌────────────────────────────────────────────────────────────────────────┐
│              BOTTOM LAYER (dof_pwm.py — PWM & UART)                       │
│  ┌──────────────────────────┐          ┌────────────────────────────┐   │
│  │ $CMD Parser (regex)      │          │ Angle → Pulse (0.5-2.5ms)  │   │
│  │                          │ ───────► │ Build P#<ch>-<us> frame    │   │
│  └──────────────────────────┘          └─────────────┬──────────────┘   │
└──────────────────────────────────────────────────────┼──────────────────┘
                              ▼ UART: P#<channel>-<pulse_us>\r\n (115200 8N1)
====================== [ 物理边界: USB / UART Serial ] ====================
                              ▼
                  [ 下位机固件: MCU (ESP32 / Arduino) ]
                              ▼ (Physical PWM Waves, 50Hz)
                          [ MG90S Servos ×2 ]
```

---

## 6. 通信协议 (Communication Protocol)

### 6.1 内部帧（GUI ↔ 中间层，不下发硬件）
```
$CMD,<pan_deg>,<tilt_deg>\n
```
`pan_deg` / `tilt_deg` 为 0~180 的整数舵机角度，仅在上位机各层间传递。

### 6.2 UART 帧（底层 → 下位机固件）
```
P#<channel>-<pulse_us>\r\n
```
| 字段 | 含义 | 取值 |
|------|------|------|
| `P#` | 帧头 | 固定 |
| `<channel>` | PWM 通道 | `1`=水平(Pan)，`2`=俯仰(Tilt) |
| `<pulse_us>` | 脉宽(微秒) | `500`~`2500`（0°~180°） |
| `\r\n` | 帧尾 | 回车换行 |

物理层：UART `115200 8N1`，无流控，ASCII 编码。每次姿态更新连发两帧（先通道1，后通道2）。

---

## 7. 系统效果图生成指引 (Visual Conceptualization)

由于当前环境下无法直接输出渲染图片，以下为您提供可用于 Midjourney / Stable Diffusion 等 AI 绘图工具的超高清效果图提示词（Prompt），以还原真实的系统工作场景：

*   **英文提示词 (Recommended for AI tools)**：
    > A realistic futuristic UI on a computer monitor showing a interactive 3D futuristic glass hemisphere control interface. Next to the monitor on a clean tech workbench, there is a small 2-axis camera gimbal prototype made of two blue MG90S micro servos, with a small camera lens mounted on top. Cyberpunk style neon subtle lighting, highly detailed, 8k resolution, engineering studio atmosphere.
*   **画面意境描述**：
    一个现代化的电子工程工作台。屏幕上运行着定制的 GUI 软件，中央显示着一个蓝光微烁、可交互的 3D 半球坐标系。屏幕旁边摆放着由两个蓝色 MG90S 微型舵机组装成的 2 自由度云台，云台顶部固定着一个精致的微型摄像头，正随着屏幕上的点击动作实时调整着朝向。

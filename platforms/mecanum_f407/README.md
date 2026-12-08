# F407 麦克纳姆巡检平台

当前开发主线：STM32F407 底盘 + 鲁班猫 RK3588 上位机 + ROS 2 / Nav2。

## 工程状态

2026-11-04 用户提供 `mecanumws2`，确认为最新可使用的上位机代码，已原样同步至 `ros2_ws/`。2026-11-03 的导航偏差作为历史记录保留。具体实测指标以开发者后续记录为准。

## 工程目录

- [firmware](firmware/README.md)：四轮 PID、麦轮运动学、编码器、HWT101 相关驱动、串口协议；原硬件设计资料仍在 firmware/docs/hardware。
- [ros2_ws](ros2_ws/)：实车底盘桥、雷达驱动、建图导航 launch、配置与地图。
- [hardware](hardware/README.md)：新增硬件参数来源、鲁班猫说明与照片。
- [最新每日记录](docs/daily/2026-11-04.md)：实验进展及待解决问题。

## 工作区现状

`chassis_bridge` 接收 `/cmd_vel`，发送 ASCII 速度命令，解析 CRC 位姿帧，发布 `/odom`、`/chassis/pose` 及 TF。`sllidar_ros2` 内包含 `map_start.launch.py` 和 `start_nv2.launch.py`。`config/nav2_real.yaml` 当前启用 Navfn 全局规划器和 Regulated Pure Pursuit 控制器。新增 `mecanum_straight_planner` 包，其配置仍被注释，未默认启用。其他参数文件不能直接互换使用。默认地图更新为 `maps/my_map.yaml`，配套图片为 `my_map.pgm`。

默认设备为底盘 `/dev/ttyUSB1`、雷达 `/dev/ttyUSB0`，实际设备号需核实。默认配置与地图路径仍指向 `/home/cat/mecanumws/`。`chassis_cmd_topic` 尚未真正接入重映射，不能依赖其默认值隔离真实电机。

## 目标架构

后续逐步增加 `mecanum_description`、`mecanum_bringup`、`mecanum_navigation`、`mecanum_simulation` 和 `inspection_manager`。这些是规划包，尚未在本次提交中实现。仿真与实车计划共用上层导航与巡检逻辑，只替换底盘和传感器来源。

当前优先事项是运动隔离、故障处置和标定，再进行导航参数优化。先独立测试前进、横移、旋转，再比较实际位移和里程计，然后核对 TF 与定位，最后分析规划和路径跟踪。不能仅凭导航失败判断官方算法不适用。

## 构建与验证状态

本次技术文档更新未运行项目代码、构建或测试。Keil 工程与包内相对目录保持原有结构；部署和构建是否成功需要在目标环境另行记录。ROS 2 版本、Ubuntu 版本与板型仍待补充。

## 技术文档目录

| 专题 | 内容 | 独立阅读 |
|---|---|---|
| [一、通信与控制链路](#communication) | F407 外设、通信、运动学、PI、里程计及桥接 | [独立 README](README_F407_通信与控制链路.md) |
| [二、AMCL 定位与路径规划](#navigation) | TF、粒子滤波、代价地图、Dijkstra / A*、RPP | [独立 README](README_AMCL_定位与路径规划.md) |
| [三、RPLIDAR C1 数据采集与发布](#lidar) | DTOF、SDK、角度补偿、LaserScan、时间同步 | [独立 README](README_RPLIDAR_C1_数据采集与发布.md) |

配图为根据原文重绘的 SVG 原理图；计算示例不是实车测量。独立文档与本页共用 `assets/`。

---

<a id="communication"></a>

## 一、通信与控制链路

> 工程：`automated-inspection-vehicle/platforms/mecanum_f407`  
> 硬件：STM32F407VET6、四轮麦克纳姆底盘、HWT101、鲁班猫 RK3588、RPLIDAR C1  
> 软件：STM32 HAL、Keil MDK、ROS 2 Jazzy（导航配置标注）  
> 范围：依据仓库 main 分支已读取的核心源码进行静态分析；不包含此前 F103 差速版本。本次未编译、烧录或实测。所有示意图与计算例子均非实测数据。

### 1. 系统架构与完整通信链路

![系统架构](assets/01_system.svg)

系统将导航决策和实时电机控制分开：RK3588 负责地图、定位、路径跟踪；F407 负责执行车体速度命令，并把编码器与航向信息转换为二维里程计。

| 链路 | 数据流 | 周期 |
|---|---|---|
| 导航指令 | Nav2 → `/cmd_vel` → bridge → USART3 → F407 | bridge 50 ms |
| 电机控制 | 车体速度 → 逆运动学 → PI → PWM | 约 10 ms |
| 速度反馈 | 四路编码器 → 计数差 → 实际轮速 | 约 10 ms |
| 航向反馈 | HWT101 → USART2 → 角度解析 | 随传感器帧到达 |
| 位置反馈 | 正运动学 → 航向旋转 → 积分 → USART3 → bridge | 约 20 ms |
| ROS 发布 | bridge → `/odom`、`/chassis/pose`、`/tf` | 随有效位姿帧 |

### 2. 源码目录与主运行链

```text
platforms/mecanum_f407/
├── firmware/
│   ├── User/main.c
│   ├── Hardware/
│   │   ├── ChassisControl.c / .h   # 当前主控制与调度
│   │   ├── ChassisConfig.h         # 几何、控制、超时参数
│   │   ├── Mecanum.c / .h         # 正逆运动学
│   │   ├── motor.c / .h           # PWM 与方向输出
│   │   ├── MotorEncoder.c / .h    # 编码器外设
│   │   ├── MotorEncoderMath.c      # 回绕差分
│   │   ├── Bluetooth.c / .h       # USART3 通信
│   │   ├── HWT101.c / .h          # USART2 接收
│   │   ├── HWT101_Parser.c / .h   # 航向解析
│   │   ├── MotorControl.c         # 遗留控制与故障检测
│   │   ├── MotorSpeedPID.c         # 遗留增量式 PID
│   │   └── MotorATune.c / .h      # A 电机调参及参数来源
│   └── MDK-ARM/F407_HAL_Template.uvprojx
└── ros2_ws/
    ├── src/chassis_bridge/src/chassis_bridge_node.cpp
    ├── src/sllidar_ros2-main/launch/
    ├── config/
    └── maps/
```

| 关键模块 | 运行状态 | 职责 |
|---|---|---|
| `ChassisControl.c` | 当前主线 | 指令解析、调度、四轮 PI、里程计、遥测 |
| `Mecanum.c` | 当前主线 | 正逆运动学、轮速限幅、单位转换 |
| `motor.c` | 当前主线 | PWM、方向极性、停止 |
| `MotorEncoder.c` | 当前主线 | 定时器编码器接口 |
| `Bluetooth.c` | 部分函数当前使用 | USART3 环形缓存及异步发送；旧摇杆入口未运行 |
| `MotorSpeedPID.c` | 遗留 | 整数增量式 PID，非当前闭环 |
| `MotorControl.c` | 遗留 | 编码器故障监测，未接入主循环 |
| `MotorATune.c` | 遗留调参入口 | 当前仅继承头文件中的初始增益 |

### 3. 上电初始化与裸机调度

```c
int main(void) {
    if (HAL_Init() != HAL_OK) Error_Handler();
    SystemClock_Config();
    if (Motor_Init() != HAL_OK) Error_Handler();
    Motor_StopAll();
    if (Chassis_Init() != HAL_OK) Error_Handler();
    while (1) {
        Chassis_Update();
        __WFI();
    }
}
```

![主循环调度](assets/02_schedule.svg)

当前不是 FreeRTOS 工程，而是裸机超级循环、串口中断与 `HAL_GetTick()` 软件调度。`__WFI()` 等待中断唤醒；`Chassis_Update()` 根据经过时间判断控制和遥测是否应执行。

`Chassis_Init()` 初始化编码器、USART3、HWT101 与 PID 状态。上电前 5 秒保持电机停止并丢弃运动命令，随后重置编码器和控制器，在有效 IMU 航向存在时建立里程计原点。这里的 5 秒是静止等待与软件归零，不表示重新完成了传感器内部标定。

```text
Chassis_Update()
 ├─ HWT101_Poll()
 ├─ Bluetooth_ReadByte() → Parse() → Chassis_SetVelocity()
 ├─ 启动校准及 300ms 指令超时判断
 ├─ elapsed >= 10ms
 │   ├─ 可选航向补偿（默认关闭）
 │   ├─ Mecanum_Inverse() → Mecanum_Limit()
 │   ├─ 四轮测速 → PI → Motor_Set()
 │   ├─ Mecanum_Forward()
 │   └─ UpdateOdometry()
 └─ elapsed_report >= 20ms → SendPose()
```

周期并非硬实时定时器任务；实际积分使用 `elapsed/1000`，不能把每次调用都假定为恰好 10ms。

### 4. 硬件资源与电机输出

| 参数 | 当前值 |
|---|---:|
| HSE / SYSCLK | 8 MHz / 168 MHz |
| APB1 / APB2 | 42 MHz / 84 MHz |
| PWM 定时器时钟 | 168 MHz |
| PWM PSC / ARR | 15 / 999 |
| 车轮半径 / 直径 | 0.04 m / 80 mm |
| 前后、左右轮中心距 | 195 mm / 195 mm |
| 运动学 K | 0.195 m |
| 每轮一圈计数 | 4000（当前配置） |
| 最大目标轮线速度 | 0.48 m/s |

| 轮位 | PWM | 方向引脚 | 编码器 | 编码器引脚 | 计数符号 |
|---|---|---|---|---|---:|
| A 左前 | TIM9_CH2 PE6 | PB15、PD1 | TIM2 | PA0、PA1 | -1 |
| B 左后 | TIM1_CH2 PE11 | PD2、PD3 | TIM3 | PA6、PA7 | -1 |
| C 右前 | TIM1_CH3 PE13 | PD4、PD5 | TIM4 | PD12、PD13 | +1 |
| D 右后 | TIM1_CH4 PE14 | PD6、PD7 | TIM8 | PC6、PC7 | +1 |

PWM 频率：

$$f_{PWM}=\frac{168\times10^6}{(15+1)(999+1)}=10500\ \mathrm{Hz}$$

`Motor_Set(id,duty)` 将有符号千分比限制在 -1000 到 +1000，A/B 软件反转极性，设置方向 GPIO 和 CCR。`duty=300` 表示逻辑正向 30% 占空比。每次改变输出前先写 CCR=0，但当前函数没有真正执行旧模块注释提到的 500ms 反转等待。`Motor_StopAll()` 将 CCR 与方向输出清零，不应等同于经过验证的机械急停或主动制动。

### 5. 下行通信：ROS 2 → F407

![串口双向通信](assets/03_serial.svg)

#### 5.1 ROS2 发送端

`chassis_bridge_node.cpp` 订阅 `geometry_msgs/msg/Twist`，通过 `cmdCallback()` 保存 `linear.x`、`linear.y` 和 `angular.z`，逐轴限制为 ±1。`sendTimer()` 每 50ms 调用 `sendCommand()`，通过 Linux 非阻塞串口 `write()` 发送：

```text
[v,0.200,0.100,0.300]
```

单位分别是 m/s、m/s、rad/s。默认 `/dev/ttyUSB1`，115200 8N1。超过 300ms 没有新 ROS 速度指令，bridge 周期发送零速度；退出时尝试发送零速度。

#### 5.2 F407 接收端

USART3 PC10(TX)、PC11(RX)，115200 8N1。`Bluetooth_Init()` 使用 `HAL_UART_Receive_IT()` 逐字节接收。中断回调只写入容量 256 的环形缓存（有效可容纳 255 字节），随后重新启动接收。主循环每次最多取 128 字节，识别 `[` 和 `]`、检查长度并调用 `Parse()`。

```text
USART3_IRQHandler
 → HAL_UART_IRQHandler
 → HAL_UART_RxCpltCallback
 → queue[256]
 → Bluetooth_ReadByte
 → Chassis_Update / Parse
 → Chassis_SetVelocity
 → goal.x / goal.y / goal.z
```

`Chassis_SetVelocity()` 在启动校准完成后接受有效有限数值；x、y 范围 ±10，z 范围 ±20。只有完整有效帧刷新 `command_tick`；300ms 未刷新则清零目标与积分并停止电机。注意，下行 ASCII 无 CRC，损坏但仍合法的数字可能被接受；串口错误也不必然立即停车，而是依赖超时逻辑。

### 6. 麦克纳姆轮正逆运动学

![轮位与典型运动](assets/04_mecanum.svg)

车体坐标：X 向前、Y 向左、Yaw 逆时针为正。令 $K=L_x+L_y=0.195\ \mathrm m$，$L_x,L_y$ 分别是中心到轮轴的纵向和横向距离。

#### 6.1 逆运动学

$$\begin{bmatrix}v_A\\v_B\\v_C\\v_D\end{bmatrix}=\begin{bmatrix}1&-1&-K\\1&1&-K\\1&1&K\\1&-1&K\end{bmatrix}\begin{bmatrix}v_x\\v_y\\\omega_z\end{bmatrix}$$

```c
float t = CHASSIS_K * b->z;
w->v[0] = b->x - b->y - t;
w->v[1] = b->x + b->y - t;
w->v[2] = b->x + b->y + t;
w->v[3] = b->x - b->y + t;
```

| 运动 | A | B | C | D |
|---|---:|---:|---:|---:|
| 前进 | + | + | + | + |
| 后退 | - | - | - | - |
| 左移 | - | + | + | - |
| 右移 | + | - | - | + |
| 逆时针自转 | - | - | + | + |

`Mecanum_Limit()` 按最大绝对轮速统一缩放，避免各轮独立截断破坏速度比例：

$$s=\frac{0.48}{\max(0.48,|v_A|,|v_B|,|v_C|,|v_D|)},\quad v_i'=sv_i$$

示例：输入 `(0.2,0.1,0.3)`，四轮目标为 `(0.0415,0.2415,0.3585,0.1585)` m/s，均无需限幅。

#### 6.2 正运动学

$$v_x=\frac{v_A+v_B+v_C+v_D}{4},\quad v_y=\frac{-v_A+v_B+v_C-v_D}{4}$$

$$\omega_z=\frac{-v_A-v_B+v_C+v_D}{4K}$$

逆运动学计算目标；正运动学使用实际测得轮速，二者不能混为一谈。

### 7. 编码器测速与 PI 闭环

四路定时器使用 `TIM_ENCODERMODE_TI12` 硬件正交计数，ARR=65535，输入滤波参数为 6。`MotorEncoder_ReadRaw()` 读取计数；`MotorEncoder_Delta()` 进行有符号回绕差分：

```c
uint32_t delta = (uint16_t)(current - previous);
return delta < 32768U ? (int32_t)delta : (int32_t)delta - 65536;
```

例如计数 65530 → 10，真实增量为 +16。该算法要求每个采样间隔实际计数变化绝对值小于 32768。

$$cps_i=\frac{sign_i\Delta C_i}{\Delta t},\quad v_i=\frac{2\pi r}{4000}cps_i$$

$$cps_{target}=\frac{4000}{2\pi r}v_{target},\quad RPM=\frac{60cps}{4000}$$

10ms 内增量 40 counts，对应 4000 counts/s、60 RPM、0.2513m/s。当前主线使用 `CHASSIS_COUNTS_REV=4000`，并不使用遗留 `MotorEncoder_PulseToSpeed()` 的 11、15 等参数。

![单轮闭环](assets/05_pid.svg)

当前 `Chassis_Update()` 内部每轮独立保存 `kp,ki,kd,integ,last,last_target` 等状态。默认 $K_p=1.5,K_i=0.2,K_d=0$，输入 counts/s，输出 PWM 千分比。因此当前实际是 PI。

$$e_k=cps_{target}-cps_{measured}$$

$$I_k=I_{k-1}+K_ie_k\Delta t,\qquad D_k=-K_d\frac{cps_k-cps_{k-1}}{\Delta t}$$

$$u_k=K_pe_k+I_k+D_k$$

例：目标 2000 counts/s，实测 1800 counts/s，周期 0.01s、原积分 0，则 P=300，I=0.4，输出 300.4，转换整数后约 30% PWM。

源码使用条件积分抗饱和：候选输出饱和且误差会加重饱和时，不接受新的积分；积分限制 ±1000。目标反转清零积分，接近零速清零积分与输出。正目标只允许非负 PWM，负目标只允许非正 PWM，不提供主动反向力矩减速。D 对测量值求导，可降低设定值突变造成的微分冲击。

![PI 响应示意](assets/06_pi_response.svg)

上图为教学示意曲线，不是用实际电机模型仿真，也不是实测。实车应记录每轮目标/实际 counts/s 与 PWM，计算稳态误差、超调量、调节时间和负载扰动响应。

### 8. USART2：HWT101 航向处理

USART2 PA3 RX，115200 8N1；使用寄存器 SR、DR 读取接收状态及数据，256 元素缓冲保存字节及接收毫秒时间戳。中断检测溢出或帧错误后标记丢失，主循环负责清理和解析。

```text
HWT101 → USART2_IRQHandler → ring buffer
 → HWT101_Poll → HWT101_ParserFeed
 → HWT101_AcceptAngle → HWT101_Read
```

| 帧字节 | 内容 |
|---|---|
| 0 | 0x55 帧头 |
| 1 | 0x53 角度帧（也识别 0x52，但不提取其角速度） |
| 6、7 | Yaw 原始值，小端有符号 int16 |
| 10 | 前十字节累加和低 8 位 |

$$\theta_{raw}=raw\frac{180}{32768}\ (\mathrm{deg})$$

`HWT101_AngleError()` 将角差归一化至 [-180°,180°)。例如 179° → -179° 实际角差 +2°，不是 -358°。`heading_deg` 是归零后的包裹角，`continuous_deg` 是展开角，`yaw_rate_dps` 是相邻角度差分，不是读取 0x52 的原始陀螺仪字段。

![角度回绕](assets/07_yaw_wrap.svg)

航向辅助默认关闭（`CHASSIS_HEADING_DEFAULT=0`）。开启后，非零目标角速度采用角速度误差补偿；零目标角速度时锁定参考航向，修正量限制 ±0.5 rad/s。它与四轮速度 PI 是不同控制层。

### 9. 里程计：车体速度转换为固定坐标位置

![坐标旋转](assets/08_rotation.svg)

F407 在启动归零时建立局部固定坐标系（随后 ROS 将其解释为 odom）。四轮正运动学获得车体速度，HWT101 提供航向。当前并非 IMU 加速度二次积分，也不是 EKF。

$$\begin{bmatrix}v_X\\v_Y\end{bmatrix}=\begin{bmatrix}\cos\theta_m&-\sin\theta_m\\\sin\theta_m&\cos\theta_m\end{bmatrix}\begin{bmatrix}v_x\\v_y\end{bmatrix}$$

$$X_{k+1}=X_k+(v_x\cos\theta_m-v_y\sin\theta_m)\Delta t$$

$$Y_{k+1}=Y_k+(v_x\sin\theta_m+v_y\cos\theta_m)\Delta t$$

其中 $\theta_m$ 是前后航向的最短角差中点（度转换为 rad）。当车体朝向 90°、沿车头以 0.2m/s 前进，odom 中的速度为 (0,0.2)m/s；10ms 增量为 (0,0.002)m。

`UpdateOdometry()` 用 IMU 航向直接设置 yaw，轮式 `actual.z` 并没有参与加权航向滤波。IMU 初始无效、连续性丢失或超过 300ms 未更新，会令 `pose.valid=0`，之后停止积分并持续上报 NaN。当前没有自动恢复原点的运行入口，且位置失效本身不触发停车。

### 10. 上行通信：24 字节二进制位姿帧

![帧结构](assets/09_packet.svg)

| 偏移 | 字节数 | 类型 / 说明 |
|---|---:|---|
| 0–1 | 2 | AA 55 |
| 2 | 1 | 01 类型 |
| 3 | 1 | 18（十六进制，即 24 字节） |
| 4–5 | 2 | uint16 序号 |
| 6–9 | 4 | uint32 上电毫秒数 |
| 10–13 | 4 | IEEE754 float32 X，m |
| 14–17 | 4 | IEEE754 float32 Y，m |
| 18–21 | 4 | IEEE754 float32 Yaw，度 |
| 22–23 | 2 | CRC16/MODBUS，小端 |

CRC 参数：初值 FFFF、反射多项式 A001、覆盖前 22 字节、无最终异或。示例（seq=100，8000ms，0.12m，0.05m，90°）：

```text
AA 55 01 18 64 00 40 1F 00 00 8F C2 F5 3D CD CC 4C 3D 00 00 B4 42 55 0C
```

`SendPose()` 通过 `Put16/Put32/PutFloat` 明确小端编码。无效位置使用 `0x7FC00000`（NaN）。`Bluetooth_SendAsync()` 将栈上 packet 复制到持久 TX 缓冲区后调用 `HAL_UART_Transmit_IT`；忙时跳过本帧，序号仍递增，便于识别丢帧。发送完成回调清除 busy。

$$t_{wire}=\frac{24\times10}{115200}=2.083\ \mathrm{ms}$$

50Hz 下约占单方向理论串口带宽 10.4%，不含其他开销。

### 11. ROS2 桥接、数据解析与反馈闭环

`chassis_bridge_node.cpp` 每 5ms 非阻塞 `readSerial()`，累计到 `rx_buffer_` 后执行 `parseFrames()`。找帧头、类型、长度、校验 CRC，失败滑动一个字节重同步；拒绝 NaN/Inf、丢弃重复序号、序号不连续时暂停跨帧差分。正确帧执行：

```text
publishPose(x,y,yaw,seq,timestamp)
 ├─ /chassis/pose (PoseStamped)
 ├─ publishOdometry → /odom (Odometry)
 └─ publishTF → odom → base_link
```

Yaw 由度转弧度，二维四元数 $q=(0,0,\sin(\theta/2),\cos(\theta/2))$。同一帧发布使用相同 ROS 接收时间；STM32 毫秒时间戳用于差分，不等同于同步的 ROS 采集时间。

$$v_X=\frac{X_k-X_{k-1}}{\Delta t},\quad v_Y=\frac{Y_k-Y_{k-1}}{\Delta t}$$

$$v_x=v_X\cos\theta+v_Y\sin\theta,\quad v_y=-v_X\sin\theta+v_Y\cos\theta$$

$$\omega_z=\frac{\operatorname{atan2}(\sin\Delta\theta,\cos\Delta\theta)}{\Delta t}$$

仅接受 5–200ms 的差分时间间隔；无有效差分时速度为零并设置高方差。此处速度是相邻位姿估计值，而不是 F407 原始轮速直接上传。

| 协方差对角项 | 当前值 | 含义 |
|---|---:|---|
| X、Y 位置 | 0.0025 m² | 标准差 0.05m |
| Yaw | 0.03 rad² | 标准差约 9.92° |
| X、Y 速度（有效差分） | 0.01 (m/s)² | 标准差 0.1m/s |
| 角速度（有效差分） | 0.04 (rad/s)² | 标准差 0.2rad/s |
| 未观测轴或无有效速度 | 1e6 | 高不确定性占位值 |

上述均为配置占位值，并非实验统计；AMCL 的运动噪声 alpha 参数是另一套模型。

### 12. 调试与风险检查

实车检查前架空轮子或可靠隔离动力，确保物理急停可用。仓库启动文件虽声明 `chassis_cmd_topic`，但没有接入重映射，不能依赖该参数隔离实车。

| 检查项 | 预期结果 / 待解决事项 |
|---|---|
| 逐轮低速方向 | 正命令与修正后正编码器反馈一致 |
| 静止归零 | 5 秒后有效航向、X/Y/Yaw 接近 0 |
| 单轴运动 | 前进 X 增、左移 Y 增、左转 yaw 增 |
| 串口断发 | 300ms 后进入停车逻辑；实测制动距离另计 |
| IMU 断流 | 位姿 NaN；当前电机仍可运动，需增加导航故障联锁 |
| 编码器故障 | 旧 `MotorControl_Update()` 未调用，堵转/反馈异常检测未接入 |
| 电机反转 | 当前 `Motor_Set()` 无 500ms 等待，需验证或完善保护 |
| UART 错误 | 接收错误依赖超时；TX busy 异常恢复需测试 |
| 四轮 PI | 同增益只是初始值，应分别标定 |
| 遥测 | 校验 CRC、序号连续性、帧间隔与位置误差 |

```bash
ros2 topic info /cmd_vel -v
ros2 topic echo /odom
ros2 topic hz /odom
ros2 topic echo /chassis/pose
ros2 run tf2_ros tf2_echo odom base_link
```

### 13. 核心调用速记

**执行链：** `/cmd_vel` → `cmdCallback` → `sendTimer` → `sendCommand` → USART3 → `Parse` → `Chassis_SetVelocity` → `Mecanum_Inverse` → `Mecanum_Limit` → `Mecanum_MpsToCounts` → 四轮 PI → `Motor_Set`。

**反馈链：** `MotorEncoder_ReadRaw` → `MotorEncoder_Delta` → `Mecanum_CountsToMps` → `Mecanum_Forward` → `UpdateOdometry`（HWT101 航向） → `SendPose` → `Bluetooth_SendAsync` → bridge `parseFrames` → `publishPose` / `publishOdometry` / `publishTF`。

### 14. 源码索引

- [F407 平台目录](https://github.com/KiloMing/automated-inspection-vehicle/tree/main/platforms/mecanum_f407)
- [固件说明](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/firmware/README.md)
- [main.c](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/firmware/User/main.c)
- [ChassisControl.c](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/firmware/Hardware/ChassisControl.c)
- [ChassisConfig.h](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/firmware/Hardware/ChassisConfig.h)
- [Mecanum.c](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/firmware/Hardware/Mecanum.c)
- [motor.c](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/firmware/Hardware/motor.c)
- [MotorEncoder.c](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/firmware/Hardware/MotorEncoder.c)
- [Bluetooth.c](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/firmware/Hardware/Bluetooth.c)
- [HWT101_Parser.c](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/firmware/Hardware/HWT101_Parser.c)
- [chassis_bridge_node.cpp](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/src/chassis_bridge/src/chassis_bridge_node.cpp)
- [第二份：AMCL 与路径规划](README_AMCL_定位与路径规划.md)

---

<a id="navigation"></a>

## 二、AMCL 定位与路径规划

> 工程：`automated-inspection-vehicle/platforms/mecanum_f407/ros2_ws`  
> 平台：RK3588 + STM32F407 麦克纳姆底盘 + RPLIDAR C1  
> 本文依据 `nav2_real.yaml`、启动文件、直线规划器与 bridge 实际源码，并参考 Nav2 Jazzy 官方实现。未编译或实车验证，插图为原理示意/简化算法计算，不是实车地图或测试曲线。

### 1. 当前技术路线与导航调用链

![导航体系](assets/10_navigation.svg)

| 功能 | 当前实现 |
|---|---|
| 建图 | SLAM Toolbox，独立建图阶段 |
| 地图加载 | map_server，`my_map.yaml` + `my_map.pgm` |
| 定位 | AMCL 自适应粒子滤波 |
| 运动模型 | `nav2_amcl::OmniMotionModel` |
| 激光观测模型 | `likelihood_field` |
| 全局规划 | Navfn，Dijkstra（`use_astar: false`） |
| 局部路径跟踪 | Regulated Pure Pursuit（RPP） |
| 自定义规划器 | StraightLinePlanner，已实现但配置注释、未默认启用 |
| 速度执行 | velocity_smoother、collision_monitor、chassis_bridge、F407 |

AMCL 回答“我在哪里”，全局规划回答“走哪条路线”，RPP 回答“当前应该怎样运动”，F407 回答“各轮怎样执行目标速度”。

#### 启动文件

| 文件 | 功能 |
|---|---|
| `map_start.launch.py` | 启动底盘、雷达、静态 TF、SLAM Toolbox、RViz |
| `start_nv2.launch.py` | 启动底盘、雷达、静态 TF 与 Nav2 bringup |
| `config/nav2_real.yaml` | 当前导航参数 |
| `maps/my_map.yaml` | 保存地图的分辨率、原点等信息 |
| `src/mecanum_straight_planner/src/straight_line_planner.cpp` | 自定义全局规划插件 |

导航启动传入 `slam=False`、`use_localization=True`、`autostart=true`、`use_sim_time=false`，3 秒延迟启动 Nav2。F407 静止归零需 5 秒，不能假定延迟 3 秒后 TF 一定可用；应检查有效里程计与生命周期状态。默认路径仍指向 `/home/cat/mecanumws/`，实际部署路径必须一致。

### 2. AMCL 与坐标系

AMCL（Adaptive Monte Carlo Localization，自适应蒙特卡洛定位）是已知地图上的概率定位算法。F407 的轮速积分存在累计误差，特别是麦克纳姆轮横移打滑时。AMCL 使用雷达匹配已知地图修正全局位置，而不回写 F407 的积分坐标。

![里程计漂移](assets/11_drift.svg)

| 输入/输出 | 数据类型或来源 |
|---|---|
| `/map` 输入 | `nav_msgs/msg/OccupancyGrid` |
| `/scan` 输入 | `sensor_msgs/msg/LaserScan` |
| `/initialpose` 输入 | `geometry_msgs/msg/PoseWithCovarianceStamped`，RViz 2D Pose Estimate |
| `odom → base_link` 输入 | chassis_bridge 动态 TF，提供运动增量 |
| `base_link → laser` 输入 | 雷达静态外参 |
| `/amcl_pose` 输出 | `geometry_msgs/msg/PoseWithCovarianceStamped` |
| `/particle_cloud` 输出 | `nav2_msgs/msg/ParticleCloud` |
| `map → odom` 输出 | AMCL 动态 TF |

![TF 树](assets/12_tf.svg)

约定 $^{A}T_B$ 将 B 系坐标变换到 A 系。AMCL 根据估计的地图位姿和对应时刻里程计位姿计算：

$$^{map}T_{odom}={}^{map}T_{base}({}^{odom}T_{base})^{-1}$$

$$^{map}T_{base}={}^{map}T_{odom}{}^{odom}T_{base}$$

例：若不考虑旋转，里程计认为 X=5m，AMCL 估计 X=4.5m，则 `map→odom` 的平移修正为 -0.5m。odom 保持连续，而 map 中的机器人全局位置可以修正。AMCL 利用 TF 获取运动增量，不直接把 `/odom` 协方差当作粒子运动模型噪声。

雷达安装默认 `x=0.10m,y=0,z=0.15m,yaw=0`，实际装配后需核对。雷达外参偏差会直接影响匹配和代价地图位置。

### 3. 粒子滤波：AMCL 的数学基础

#### 3.1 贝叶斯估计

粒子 $s_i=(x_i,y_i,\theta_i,w_i)$ 表示一种可能的机器人位姿及权重。目标是估计给定历史观测 $z$ 与运动 $u$ 后的后验概率：

$$bel(x_t)=p(x_t|z_{1:t},u_{1:t})$$

预测：

$$\overline{bel}(x_t)=\int p(x_t|x_{t-1},u_t)bel(x_{t-1})dx_{t-1}$$

更新：

$$bel(x_t)=\eta p(z_t|x_t)\overline{bel}(x_t)$$

$\eta$ 为归一化系数。粒子滤波以有限随机样本近似后验分布，而不是仅维护一个确定坐标。

![粒子滤波流程](assets/13_particles.svg)

| 阶段 | 实际意义 |
|---|---|
| 初始化 | 初始位姿及协方差附近采样；全局重定位时可在地图空闲区域采样 |
| 预测 | 依据 odom 增量移动粒子，叠加随机噪声 |
| 观测更新 | 比较每个粒子的激光终点与地图，计算权重 |
| 归一化 | 将权重缩放，使总和为 1 |
| 重采样 | 高权重假设被选中的概率更大，低权重假设减少 |
| 输出 | 聚类统计估计位姿与协方差，输出 TF |

#### 3.2 OmniMotionModel：为什么适合麦克纳姆轮

当前 `alpha1` 到 `alpha5` 均为 0.2；它们是运动噪声系数，不是 `/odom` 消息的固定协方差。

设 odom 位姿变化为 $(\Delta x,\Delta y,\Delta\theta)$，$d=\sqrt{\Delta x^2+\Delta y^2}$，$a=\Delta\theta$。按 Jazzy `omni_motion_model.cpp` 的具体实现：

$$\sigma_t=\sqrt{\alpha_3d^2+\alpha_4a^2}$$

$$\sigma_r=\sqrt{\alpha_1a^2+\alpha_2d^2}$$

$$\sigma_s=\sqrt{\alpha_4a^2+\alpha_5d^2}$$

| 参数 | 公式中作用 |
|---|---|
| alpha1 | 旋转引起旋转噪声 |
| alpha2 | 平移引起旋转噪声 |
| alpha3 | 平移引起沿运动方向的噪声 |
| alpha4 | 旋转引起平移和横向噪声 |
| alpha5 | 平移引起额外横向噪声 |

对每个粒子采样 $\hat d=d+\mathcal N(0,\sigma_t^2)$、$\hat a=a+\mathcal N(0,\sigma_r^2)$、$\hat s=\mathcal N(0,\sigma_s^2)$。运动方位 $\beta$ 为 odom 位移方位相对旧 odom 航向的角差，再加粒子自身航向。按源码符号约定：

$$x_i'=x_i+\hat d\cos\beta+\hat s\sin\beta$$

$$y_i'=y_i+\hat d\sin\beta-\hat s\cos\beta,\qquad \theta_i'=\theta_i+\hat a$$

例如直行 0.2m、无旋转且五个 alpha 均 0.2，三个模型噪声标准差数值均约 0.0894（平移/横向为 m，旋转为 rad，属于模型参数下的计算，不是实测）。运动模型明确允许任意平移方位，因此可描述横移。

### 4. 激光似然场与权重计算

![似然场匹配](assets/14_likelihood.svg)

假设粒子在 map 中的位姿为 $(x,y,\theta)$；先用雷达静态外参得到雷达地图位姿 $(x_l,y_l,\theta_l)$。对于激光距离 $r$ 与雷达角度 $\phi$，观测终点为：

$$X=x_l+r\cos(\theta_l+\phi),\qquad Y=y_l+r\sin(\theta_l+\phi)$$

似然场预先记录各地图栅格到最近占用栅格的距离 $d$，最大距离限制 2m。正确的粒子通常让更多激光终点贴近障碍物。

单束命中项：

$$p_{hit}=\exp\left(-\frac{d^2}{2\sigma_{hit}^2}\right)$$

![高斯命中项](assets/15_gaussian.svg)

| 距离 d（m） | sigma_hit=0.2 时命中项 |
|---:|---:|
| 0 | 1.0000 |
| 0.1 | 0.8825 |
| 0.2 | 0.6065 |
| 0.4 | 0.1353 |
| 0.6 | 0.0111 |

Jazzy 当前 `LikelihoodFieldModel` 不是简单地将全部激光束概率相乘。按源码对有效采样束计算：

$$p_j=z_{hit}\exp(-d_j^2/(2\sigma_{hit}^2))+z_{rand}/r_{max}$$

$$\tilde w_i=w_i\left(1+\sum_j p_j^3\right),\quad w_i'=\frac{\tilde w_i}{\sum_k\tilde w_k}$$

其中 $r_{max}$ 为模型实际使用的扫描最大范围。该实现跳过最大量程与 NaN 观测，采用三次方加和的经验式，不应将教材的独立观测乘积写成这份源码的实际实现。

| 参数 | 当前值 | 含义 |
|---|---:|---|
| `laser_model_type` | likelihood_field | 似然场 |
| `laser_likelihood_max_dist` | 2.0m | 障碍距离场截断距离 |
| `sigma_hit` | 0.2m | 激光命中容差 |
| `z_hit` / `z_rand` | 0.5 / 0.5 | 命中与随机测量项系数 |
| `max_beams` | 60 | 扫描束抽样控制参数，不代表每次恰好 60 束 |
| `laser_max_range` | 100m | 配置上限，仍受实际扫描 range_max 限制 |
| `do_beamskip` | false | 当前未启用束跳过（likelihood_field_prob 才有对应实现） |

### 5. KLD 自适应采样与 AMCL 更新

当前参数：

```yaml
min_particles: 500
max_particles: 2000
pf_err: 0.05
pf_z: 0.99
resample_interval: 1
update_min_d: 0.1
update_min_a: 0.1
recovery_alpha_fast: 0.0
recovery_alpha_slow: 0.0
```

KLD（Kullback–Leibler divergence）自适应采样根据占用的粒子分布分箱数 k 确定采样数。常用近似形式：

$$N=\left\lceil\frac{k-1}{2\epsilon}\left(1-\frac{2}{9(k-1)}+z\sqrt{\frac{2}{9(k-1)}}\right)^3\right\rceil$$

实现对 N 进行最小/最大粒子数约束，k≤1 时返回上限。`pf_err` 对应误差参数；`pf_z` 在 Jazzy 源码中直接赋给 `pop_z` 并进入公式，不能直接把配置 0.99 等同于经过正态分位数转换的 99% 置信保证。实际采样数还受重采样停止条件影响。

正常运动中，AMCL 按里程计分量变化阈值触发滤波更新：`update_min_d=0.1m`、`update_min_a=0.1rad≈5.73°`；首次或强制更新存在例外。`resample_interval=1` 表示每次符合条件的滤波更新执行重采样，而不是每秒一次。快速/慢速恢复系数均为 0，不能依赖随机粒子注入实现自动恢复。

### 6. 地图与代价地图

`my_map.yaml` 当前：

```yaml
image: my_map.pgm
mode: trinary
resolution: 0.050
origin: [-14.776, -9.355, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

地图栅格边长 0.05m。对于原点无旋转的地图，栅格中心到地图坐标的变换为：

$$x=x_0+(m_x+0.5)r,\qquad y=y_0+(m_y+0.5)r$$

PGM 图像行方向与地图 y 轴方向不同，直接操作图片像素时需处理翻转。OccupancyGrid 使用 -1/0–100 表示未知/占用概率，Costmap 则使用 0–255 的代价值。

![代价地图](assets/16_costmap.svg)

| Costmap 代价 | 含义 |
|---:|---|
| 0 | 自由空间 |
| 1–252 | 非致命通行代价 |
| 253 | 内切膨胀障碍 |
| 254 | 致命障碍 |
| 255 | 未知 |

| 参数 | 全局 | 局部 |
|---|---|---|
| 坐标系 | map | odom |
| 分辨率 | 0.05m | 0.05m |
| 范围 | 全地图 | 3×3m 滚动窗口 |
| 更新/发布频率 | 1/1Hz | 5/2Hz |
| 地图层 | StaticLayer、ObstacleLayer、InflationLayer | VoxelLayer、InflationLayer |
| 雷达障碍标记/清除 | 2.5m / 3.0m | 2.5m / 3.0m |
| robot_radius | 0.22m | 0.22m |
| inflation_radius | 0.20m | 0.20m |
| cost_scaling_factor | 5.0 | 5.0 |

局部 YAML 虽定义 `static_layer`，但不在 `plugins` 中，因此未启用。膨胀半径小于机器人半径，可能导致膨胀/内切代价覆盖不足，需依据实际轮廓和离障距离验证，不应将示意图中的膨胀宽度当成当前实测值。

### 7. 全局路径规划：Navfn 与 Dijkstra

当前真实配置：

```yaml
planner_plugins: ["GridBased"]
GridBased:
  plugin: "nav2_navfn_planner::NavfnPlanner"
  tolerance: 0.5
  use_astar: false
  allow_unknown: true
```

`expected_planner_frequency: 20.0` 是期望频率/性能检查参数，并不意味着一定每秒执行 20 次路径搜索。实际重规划由导航行为树及请求调度控制。

#### 7.1 图搜索原理

将可通行栅格抽象为图节点，边权重由距离和通行代价决定。Dijkstra 维护起始节点到候选节点的累计代价，并进行松弛：

$$g(v)\leftarrow\min\{g(v),g(u)+c(u,v)\}$$

A* 引入到目标的启发函数：

$$f(n)=g(n)+h(n)$$

四邻域单位代价的简化模型可采用曼哈顿距离 $h=|x-x_g|+|y-y_g|$；实际 Navfn 采用导航势场传播与路径提取，不是简单的四邻域父指针回溯。Dijkstra 在当前配置启用，A* 仅作为算法对照。

![搜索对比](assets/17_search.svg)

图中使用同一张人工栅格地图、单位代价、四邻域、相同起终点，运行真实的简化 Dijkstra/A* 搜索；节点数仅代表该教学实验，不是 Navfn 性能测试。

#### 7.2 运行调用链

```text
RViz Nav2 Goal → /navigate_to_pose (Action)
 → bt_navigator → ComputePathToPose
 → /compute_path_to_pose (Action) → planner_server
 → GridBased / NavfnPlanner::createPlan()
 → 势场传播 → 路径提取 → nav_msgs/msg/Path (/plan)
 → FollowPath (Action) → controller_server
```

全局规划器输出 map 坐标系的一组 `PoseStamped`，不是车轮 PWM，也不是一组速度指令。`tolerance=0.5` 允许在目标不可达情况下搜索邻近可达点；`allow_unknown=true` 允许规划经过未知区域，需结合安全策略验证。

### 8. 自定义 StraightLinePlanner 插件

源码继承 `nav2_core::GlobalPlanner`，通过 `PLUGINLIB_EXPORT_CLASS` 注册。`configure()` 获取 costmap、坐标系和参数；`createPlan()` 生成 `nav_msgs/msg/Path`。

$$d=\sqrt{(x_1-x_0)^2+(y_1-y_0)^2}$$

$$s=\min(resolution,r_{costmap}/2),\quad N=\max(1,\lceil d/s\rceil)$$

$$t_i=i/N,\qquad x_i=x_0+t_i(x_1-x_0),\quad y_i=y_0+t_i(y_1-y_0)$$

默认插值分辨率 0.02m，地图分辨率 0.05m，因此步长上限 0.02m。路径包含 N+1 个点；路径朝向由 `atan2(dy,dx)` 得到，最后一个 pose 直接覆盖为目标 pose。

![直线规划对比](assets/18_straight.svg)

```cpp
if (!costmap_->worldToMap(x, y, mx, my)) {
    throw nav2_core::NoValidPathCouldBeFound("Straight path outside map");
}
const unsigned char cost = costmap_->getCost(mx, my);
if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
    throw nav2_core::NoValidPathCouldBeFound("Straight path blocked");
}
```

它检查路径采样点是否越界、是否遇到代价≥253 的栅格（包括未知），并响应取消请求。不能保证独立的完整轮廓碰撞检查，也不会自动绕障或回退到 A*。`forward_only`、`lateral_tolerance` 虽读取并校验，却未在 `createPlan()` 中实际限制目标。当前 YAML 插件段落为注释，不能声称此规划器正在执行导航。

### 9. 局部路径跟踪：Regulated Pure Pursuit

```yaml
FollowPath:
  plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
  desired_linear_vel: 0.40
  lookahead_dist: 0.30
  use_velocity_scaled_lookahead_dist: false
  use_rotate_to_heading: true
  rotate_to_heading_angular_vel: 3.0
  rotate_to_heading_min_angle: 0.35
  allow_reversing: false
  use_collision_detection: true
  use_regulated_linear_velocity_scaling: false
  use_cost_regulated_linear_velocity_scaling: false
```

控制器裁剪并转换全局路径，在机器人坐标系选取前视点 $(x_l,y_l)$，通过圆弧几何求曲率。当前固定前视距离 0.30m，接近路径末端时实际前视点距离可能小于配置值。

![纯追踪几何](assets/19_pursuit.svg)

$$L_d^2=x_l^2+y_l^2,\quad \kappa=\frac{2y_l}{x_l^2+y_l^2},\quad R=1/\kappa$$

$$\omega=v\kappa$$

若前视点为 (0.24,0.18)m，则 $L_d=0.30m,\kappa=4m^{-1}$。正常曲线跟踪分支、线速度 0.4m/s 时，基础角速度为 1.6rad/s。当前 `use_rotate_to_heading=true` 且前视方位约 36.87°，超过 0.35rad 阈值时可能先进入原地旋转分支；因此该算例只是几何公式演示，并非保证真实输出的命令。

| 调节机制 | 当前配置 |
|---|---|
| controller_frequency | 20Hz |
| 接近目标减速距离 | 0.50m |
| 最小接近线速度 | 0.10m/s |
| 旋转角速度设定 | 3.0rad/s |
| 最大角加速度 | 2.0rad/s² |
| 曲率/代价速度调节 | 两项均关闭 |
| 碰撞预测 | 启用，最长预测时间参数 1s，受前视点距离等限制 |
| 目标 XY / yaw 容差 | 0.15m / 0.30rad（约17.19°） |
| 进度检测 | 15s 内移动至少0.10m |

RPP 主体输出 $(v_x,0,\omega_z)$，不是利用麦克纳姆横移的完整全向控制器。它是路径跟踪控制器，不执行类似 Dijkstra 的局部图搜索；发现碰撞风险可拒绝控制请求，由行为树触发重规划或恢复。后续可对照 MPPI Omni，但本文不更改现有路线。

### 10. 从路径点到 F407 的计算链

![控制反馈](assets/20_control_chain.svg)

假设 AMCL 估计位姿 (1,2,0°)，目标 (4,5,90°)，Navfn 依据代价地图生成路径。为演示下位机约束，假设跟踪器在某一正常跟踪周期输出 $(0.4,0,1.6)$，且平滑与碰撞监控后仍为该请求（不代表上一节例子一定触发此分支）。

bridge 逐轴限幅后发送：

```text
[v,0.400,0.000,1.000]
```

F407 逆运动学，$K=0.195m$：

$$v_A=v_B=0.4-0.195=0.205$$

$$v_C=v_D=0.4+0.195=0.595$$

最大目标轮速 0.48m/s，比例 $s=0.48/0.595=0.80672$。

| 轮 | 限幅前 m/s | 限幅后 m/s | 目标 counts/s（约） |
|---|---:|---:|---:|
| A | 0.205 | 0.16538 | 2632 |
| B | 0.205 | 0.16538 | 2632 |
| C | 0.595 | 0.48000 | 7639 |
| D | 0.595 | 0.48000 | 7639 |

$$cps=\frac{4000v}{2\pi\cdot0.04}$$

对应车体目标线速度约 0.32269m/s，角速度约 0.80672rad/s；实测速度还取决于闭环动态与地面打滑。

速度链按当前配置/标准 bringup 意图为控制器速度输出 → velocity_smoother → collision_monitor（`cmd_vel_smoothed` 输入、`cmd_vel` 输出）→ bridge → F407。安装的 Nav2 bringup 版本决定具体重映射，实机用 `ros2 topic info -v` 核实。F407 的编码器反馈和航向积分形成 odom，AMCL 继续全局定位，控制器每周期重新计算速度。

### 11. 关键节点、话题及启动调试

| 节点 | 主要接口 |
|---|---|
| map_server | `/map` |
| sllidar_node | `/scan` |
| chassis_bridge_node | `/cmd_vel`、`/odom`、`/chassis/pose`、`/tf` |
| amcl | `/initialpose`、`/amcl_pose`、`/particle_cloud`、`map→odom` |
| bt_navigator | `/navigate_to_pose`、`/navigate_through_poses` |
| planner_server | `/compute_path_to_pose`、`/plan` |
| controller_server | `/follow_path`、速度输出 |
| velocity_smoother | 平滑控制器速度 |
| collision_monitor | `/scan`、`cmd_vel_smoothed`、`cmd_vel` |
| behavior_server | spin、backup、drive_on_heading、wait 等恢复行为 |
| waypoint_follower | 多点任务 |

先可靠隔离电机动力：`chassis_cmd_topic` 虽有默认 `/cmd_vel_manual`，但启动文件未实际接入 remappings，不能依赖该参数进行安全隔离。

```bash
ros2 launch sllidar_ros2 start_nv2.launch.py
ros2 lifecycle get /amcl
ros2 topic echo /amcl_pose
ros2 topic echo /particle_cloud
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo map base_link
ros2 topic echo /plan
ros2 topic info /cmd_vel -v
ros2 topic hz /scan
ros2 topic hz /odom
ros2 run rqt_graph rqt_graph
```

建议先检查 odom 单轴运动和雷达外参，再在 RViz 设置初始位姿、观察粒子收敛和全局 TF；然后测试全局路径；最后低速实车验证跟踪与停障。不要将定位错误简单归因于全局规划算法。

### 12. 当前配置的问题与验证方向

| 问题 | 原因与验证方向 |
|---|---|
| 运动隔离 | 启动参数未接入 remap，优先修复或物理隔离 |
| 定位断流 | F407 IMU 失效停止位姿更新但未联锁停车，须验证导航故障处置 |
| 速度约束不一致 | RPP 3rad/s 旋转设定，Bridge ±1，轮速再限幅；测试各级输出 |
| 膨胀范围偏小 | inflation_radius 0.20m < robot_radius 0.22m，核查轮廓与清障距离 |
| AMCL 噪声未标定 | alpha 均 0.2，记录直行、横移、旋转的重复测量误差 |
| 定位更新阈值 | 0.1m、0.1rad，低速时需检查实际更新间隔与匹配质量 |
| RPP 全向能力 | vy 主要为零，不宜将其称为麦轮全向跟踪算法 |
| 自定义插件 | 未默认启用，部分参数未使用，不能自动绕障 |
| 未知区域 | Navfn allow_unknown=true，需明确巡检区域的通行策略 |
| 时间同步 | ROS 接收时间与 STM32 采样时间不同，需测试 TF/scan 时间匹配 |

### 13. 源码与官方资料

**仓库源码**

- [F407 平台](https://github.com/KiloMing/automated-inspection-vehicle/tree/main/platforms/mecanum_f407)
- [nav2_real.yaml](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/config/nav2_real.yaml)
- [start_nv2.launch.py](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/src/sllidar_ros2-main/launch/start_nv2.launch.py)
- [map_start.launch.py](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/src/sllidar_ros2-main/launch/map_start.launch.py)
- [straight_line_planner.cpp](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/src/mecanum_straight_planner/src/straight_line_planner.cpp)
- [my_map.yaml](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/maps/my_map.yaml)
- [第一份：F407 通信与控制链路](README_F407_通信与控制链路.md)

**Nav2 Jazzy 参考**

- [AMCL 参数](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/others/configuring_amcl/)
- [AMCL 节点源码](https://api.nav2.org/nav2-jazzy/html/amcl__node_8cpp_source.html)
- [OmniMotionModel 源码](https://api.nav2.org/nav2-jazzy/html/omni__motion__model_8cpp_source.html)
- [LikelihoodFieldModel 源码](https://api.nav2.org/nav2-jazzy/html/likelihood__field__model_8cpp_source.html)
- [粒子滤波源码](https://api.nav2.org/nav2-jazzy/html/pf_8c_source.html)
- [Navfn 参数](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/planners_plugins/configuring_navfn/)
- [RPP 参数](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/)

---

<a id="lidar"></a>

## 三、RPLIDAR C1 数据采集与发布

> 工程：`automated-inspection-vehicle/platforms/mecanum_f407`  
> 硬件：RPLIDAR C1、鲁班猫 RK3588、STM32F407 麦克纳姆底盘  
> 软件：SLLIDAR SDK、ROS 2 Jazzy（导航配置标注）、SLAM Toolbox、Nav2  
> 范围：基于前次读取的仓库 main 分支驱动、SDK、启动文件及导航配置进行静态分析。厂商 SDK 与驱动为集成使用的现有代码。配图均为原理示意，算例为数学计算，未运行实车或采集真实扫描数据。

### 1. 系统架构与感知数据链路

![激光雷达数据链路](assets/21_lidar_pipeline.svg)

RPLIDAR C1 通过 USB 转串口直接与 RK3588 通信，STM32F407 不参与雷达数据解包。F407 通过另一串口上传底盘位姿，ROS 2 中的 TF 将环境观测与底盘运动联系起来。

| 链路 | 数据 | 作用 |
|---|---|---|
| 雷达 → RK3588 | 距离、角度、测量质量 | 感知外部环境 |
| F407 → chassis_bridge | X、Y、Yaw | 估计底盘运动 |
| sllidar_node → `/scan` | `sensor_msgs/msg/LaserScan` | 标准化环境观测 |
| chassis_bridge → `/odom`、`/tf` | 位姿与速度、动态 TF | 运动反馈 |
| SLAM Toolbox / AMCL | 扫描与 TF | 建图 / 已知地图定位 |
| Nav2 Costmap | `/scan`、地图及 TF | 障碍物标记与清除 |
| Nav2 → F407 | `/cmd_vel` → 串口指令 | 执行规划运动 |

### 2. 源码结构与当前参数

```text
platforms/mecanum_f407/ros2_ws/
├── config/nav2_real.yaml
└── src/sllidar_ros2-main/
    ├── src/sllidar_node.cpp
    ├── launch/
    │   ├── sllidar_c1_launch.py
    │   ├── map_start.launch.py
    │   └── start_nv2.launch.py
    └── sdk/
        ├── include/sl_lidar_cmd.h
        └── src/
            ├── sl_serial_channel.cpp
            ├── sl_async_transceiver.cpp
            ├── sl_lidarprotocol_codec.cpp
            ├── sl_lidar_driver.cpp
            ├── arch/linux/net_serial.cpp
            └── dataunpacker/
                ├── dataunpacker.cpp
                └── unpacker/
                    ├── handler_normalnode.cpp
                    ├── handler_capsules.cpp
                    └── handler_hqnode.cpp
```

| 参数 | 当前实车 launch 配置 | 说明 |
|---|---|---|
| channel_type | serial | 串口通信 |
| serial_port | `/dev/ttyUSB0` | 设备号需在板端核实 |
| serial_baudrate | 460800 | 波特率 |
| scan_mode | Standard | 请求厂商扫描模式 |
| frame_id | laser | 雷达数据坐标系 |
| inverted | false | 参与扫描数组顺序处理 |
| angle_compensate | true | 开启角度补偿 |
| scan_frequency | 10 Hz（节点默认） | 用于估算补偿倍率，不是实测频率 |
| laser_x / y / z | 0.10 / 0 / 0.15 m | 相对 base_link 安装平移 |
| laser_yaw | 0 rad | 默认安装旋转 |
| use_sim_time | false | 实车 ROS 时间 |

启动文件覆盖节点内部默认的串口波特率、坐标系等参数。单独运行 `ros2 run` 时不能默认得到与实车 launch 相同的配置。

### 3. 激光测距与角度采样

#### 3.1 DTOF 测距

![DTOF 测距原理](assets/22_dtof.svg)

DTOF（Direct Time of Flight）的基础模型是通过光的往返飞行时间计算距离。忽略内部延迟、光路差异等因素：

$$
d=\frac{c\Delta t}{2}
$$

其中 $c\approx3\times10^8\ \mathrm{m/s}$，$\Delta t$ 为往返时间。若目标距离为 3 m：

$$
\Delta t=\frac{2d}{c}=\frac{6}{3\times10^8}=20\ \mathrm{ns}
$$

实际光电测量与校准由雷达内部完成；上位机读取的是测量结果，并不直接计算光的飞行时间。

#### 3.2 扫描频率、采样频率和角分辨率

一个测量节点可抽象为 $P_i=(r_i,\theta_i,q_i)$，分别表示距离、角度与测量质量。

设采样频率为 $f_s$，旋转频率为 $f_r$，则理想每圈原始点数和平均角度间隔为：

$$
N_{raw}\approx\frac{f_s}{f_r},\qquad \Delta\theta_{raw}\approx\frac{360^\circ}{N_{raw}}
$$

以 5000 次/s、10 圈/s 为计算条件：

$$
N_{raw}=500,\qquad \Delta\theta_{raw}=0.72^\circ,\qquad T=\frac1{10}=0.1\ \mathrm{s}
$$

这是条件算例，实际采样率、测距范围和工作模式应以启动日志、设备规格与实测为准；原始角度不必严格等间隔。

### 4. SDK 初始化、异步接收与整圈缓存

#### 4.1 节点初始化

`main()` 创建 `SLlidarNode`，调用 `work_loop()`；构造函数先创建 `scan` 发布者。初始化流程如下：

```mermaid
flowchart TD
    A[main: rclcpp init] --> B[构造 SLlidarNode / 创建发布者]
    B --> C[init_param 读取 launch 参数]
    C --> D[createLidarDriver / createSerialPortChannel]
    D --> E[connect 连接串口]
    E --> F[getDeviceInfo / getHealth]
    F --> G{设备信息和健康检查通过?}
    G -->|否| H[返回错误]
    G -->|是| I[setMotorSpeed]
    I --> J[查询支持模式并请求 Standard]
    J --> K[work_loop 获取扫描]
```

对应核心代码（摘录）：

```cpp
drv = *createLidarDriver();
_channel = *createSerialPortChannel(serial_port, serial_baudrate);
if (SL_IS_FAIL(drv->connect(_channel))) {
    delete drv;
    return -1;
}
```

当 `scan_mode` 非空，节点先调用 `getAllSupportedScanModes()`，按名称选择模式 ID，随后调用 `startScanExpress()`；SDK 内部再决定具体启动路径。不能仅凭 API 名称断言线路上一定采用 Express 压缩格式。设备返回的 `current_scan_mode.us_per_sample` 和 `max_distance` 用于后续参数计算。

#### 4.2 数据解包及缓存

![SDK 调用链](assets/23_sdk_chain.svg)

| 模块 | 职责 |
|---|---|
| SerialPortChannel | 封装 Linux 串口读写、等待数据 |
| AsyncTransceiver | 异步通信 |
| RPLidarProtocolCodec | 解析通信协议 |
| LIDARSampleDataUnpacker | 根据响应类型选择解包处理器 |
| 各 handler | 将不同测量格式转换为 HQ 节点 |
| ScanDataHolder | 整圈扫描缓存 |
| RawSampleNodeHolder | 原始节点缓存 |

`sl_lidar_driver.cpp` 中的回调：

```cpp
virtual void onHQNodeDecoded(
    _u64 timestamp_uS,
    const rplidar_response_measurement_node_hq_t* node)
{
    _scanHolder.pushScanNodeData(timestamp_uS, node);
    _rawSampleNodeHolder.pushNode(timestamp_uS, node);
}
```

`grabScanDataHq()` 内部调用 `grabScanDataHqWithTimeStamp()`，等待可用扫描缓存，将不超过调用者容量的节点复制至数组，再解锁。SDK 的测量时间戳在这个不带时间戳输出的 API 中未向 ROS 节点返回。

#### 4.3 普通测量节点解包示例

`handler_normalnode.cpp` 的普通节点处理器逐字节检查同步位与校验位，将普通节点转换成 HQ 格式，以下为关键代码摘录：

```cpp
hqNode.angle_z_q14 =
    (((node->angle_q6_checkbit) >> RPLIDAR_RESP_MEASUREMENT_ANGLE_SHIFT) << 8) / 90;
hqNode.dist_mm_q2 = node->distance_q2;
hqNode.flag = node->sync_quality & RPLIDAR_RESP_MEASUREMENT_SYNCBIT;
```

普通节点处理器只是 SDK 多种解包路径之一；具体使用哪个处理器取决于设备的实际响应类型。本次没有串口抓包，因此不声称已验证 C1 当前在线数据帧的类型和内容。

### 5. HQ 数据结构与定点数转换

![HQ 数据格式](assets/24_hq_node.svg)

```cpp
typedef struct sl_lidar_response_measurement_node_hq_t
{
    sl_u16 angle_z_q14;
    sl_u32 dist_mm_q2;
    sl_u8  quality;
    sl_u8  flag;
} __attribute__((packed)) sl_lidar_response_measurement_node_hq_t;
```

| 字段 | 字节数 | 含义 |
|---|---:|---|
| angle_z_q14 | 2 | 定点编码角度 |
| dist_mm_q2 | 4 | 定点编码距离 |
| quality | 1 | 测量质量 |
| flag | 1 | 同步等标志 |

结构总长为 8 B，是 SDK 内统一节点格式，不表示每个线上数据帧固定为 8 B。

#### 5.1 角度转换

`getAngle()`：

```cpp
return node.angle_z_q14 * 90.f / 16384.f;
```

$$
\theta_{deg}=\frac{a\times90}{2^{14}}=\frac{a\times360}{2^{16}},\qquad \theta_{rad}=\frac{2\pi a}{65536}
$$

| a | 角度 |
|---:|---:|
| 0 | 0° |
| 8192 | 45° |
| 16384 | 90° |
| 32768 | 180° |
| 49152 | 270° |
| 65535 | 约 359.9945° |

定点角度步长为 $360/65536\approx0.005493^\circ$，仅代表数值编码分辨率，不是实际独立采样角间隔。

#### 5.2 距离转换与质量

```cpp
float read_value = (float)nodes[i].dist_mm_q2 / 4.0f / 1000;
scan_msg->intensities[i] = (float)(nodes[i].quality >> 2);
```

$$
r_{mm}=\frac{D}{4},\qquad r_m=\frac{D}{4000},\qquad I=\left\lfloor\frac{q}{4}\right\rfloor
$$

若 $D=8000$，$q=188$，则 $r_m=2$ m，$I=47$。距离编码量化单位为 0.25 mm，不代表实际测距精度。`intensities` 保存的是厂商定义的质量数据，不是标定后的物理反射率。

### 6. 整圈采集、排序与角度补偿

#### 6.1 获取扫描数据

```cpp
sl_lidar_response_measurement_node_hq_t nodes[8192];
size_t count = _countof(nodes);
start_scan_time = this->now();
op_result = drv->grabScanDataHq(nodes, count);
end_scan_time = this->now();
scan_duration = (end_scan_time - start_scan_time).seconds();
if (op_result == SL_RESULT_OK) {
    op_result = drv->ascendScanData(nodes, count);
    // 根据 angle_compensate 处理并发布
}
```

8192 是数组容量，不是每圈原始点数。`count` 输入时是容量，成功返回时是实际复制的数量。`ascendScanData()` 负责整理和排序，使有效点按角度排列。获取失败时本轮不正常发布；若排序返回全无效的对应错误，源码有单独的发布分支。

#### 6.2 计算补偿倍率

```cpp
int points_per_circle = (int)(1000*1000 /
    current_scan_mode.us_per_sample / scan_frequency);
angle_compensate_multiple = points_per_circle / 360.0 + 1;
```

设采样周期为 $t_s$ 微秒，参数扫描频率为 $f$ Hz：

$$
N_{est}=\left\lfloor\frac{10^6}{t_s f}\right\rfloor,\qquad
M=\max\left(1,\left\lfloor\frac{N_{est}}{360}+1\right\rfloor\right)
$$

$$
N_{out}=360M
$$

若 $t_s=200\ \mu s$，$f=10$ Hz，则 $N_{est}=500$、$M=2$、$N_{out}=720$。此时内部补偿栅格为每度 2 格，步长 0.5°。

#### 6.3 角度索引映射与复制填充

![角度补偿](assets/25_angle_compensation.svg)

代码的主要逻辑（简化摘录，保留实际映射关系）：

```cpp
float angle = getAngle(nodes[i]);
int angle_value = (int)(angle * angle_compensate_multiple);
if ((angle_value - angle_compensate_offset) < 0)
    angle_compensate_offset = angle_value;
for (j = 0; j < angle_compensate_multiple; j++) {
    int index = angle_value - angle_compensate_offset + j;
    if (index >= angle_compensate_nodes_count)
        index = angle_compensate_nodes_count - 1;
    angle_compensate_nodes[index] = nodes[i];
}
```

对有效节点（距离编码非零），将原始角度映射到数组索引：

$$
k=\lfloor M\theta_{deg}\rfloor-o
$$

其中 $o$ 是源码中的角度补偿偏移。以 $M=2$、$o=0$、角度 45.7° 为例，$k=91$，节点复制到 91、92 两格。若后续节点写入相同索引，后写入的数据会覆盖之前的值。

| 原始角度 | M=2 时索引 | 写入位置 |
|---:|---:|---|
| 0.1° | 0 | 0、1 |
| 0.8° | 1 | 1、2 |
| 1.5° | 3 | 3、4 |
| 2.7° | 5 | 5、6 |

该算法为索引映射与复制填充，并非线性距离插值；初始化为零且未填充的格子最终转换为 Inf。补偿点数增加不意味着新增真实测量，也不意味着硬件精度提高。

### 7. LaserScan 消息转换与坐标约定

#### 7.1 标准消息字段

| 字段 | 含义 | 单位 |
|---|---|---|
| header.stamp | 首束采集时刻（消息规范语义） | ROS 时间 |
| header.frame_id | 雷达坐标系 | laser |
| angle_min / angle_max | 起止角度 | rad |
| angle_increment | 相邻角度间隔 | rad |
| time_increment | 相邻采样时间间隔 | s |
| scan_time | 相邻扫描之间的时间（规范语义） | s |
| range_min / range_max | 有效测距范围 | m |
| ranges | 距离数组 | m |
| intensities | 测量质量数组 | 设备定义 |

当前实现的 `header.stamp` 与 `scan_time` 只是调用前时间与调用耗时，可能不严格满足上述规范语义，详见第 11 节。

#### 7.2 扫描角度与数组方向

![角度方向转换](assets/26_angle_direction.svg)

当前补偿模式传入 `angle_min=0`、`angle_max=2π`，且 `inverted=false`。

```cpp
bool reversed = (angle_max > angle_min);
if (reversed) {
    scan_msg->angle_min = M_PI - angle_max;
    scan_msg->angle_max = M_PI - angle_min;
} else {
    scan_msg->angle_min = M_PI - angle_min;
    scan_msg->angle_max = M_PI - angle_max;
}
bool reverse_data = (!inverted && reversed) || (inverted && !reversed);
```

当前配置得到角度范围 $[-\pi,\pi]$，并将距离和质量数组倒序写入，原始节点索引 $k$ 对应消息索引 $i=N-1-k$。

$$
\Delta\theta=\frac{\theta_{max}-\theta_{min}}{N-1},\qquad
\theta_i=\theta_{min}+i\Delta\theta
$$

因此在当前整圈补偿模式下：

$$
\theta_i=-\pi+(N-1-k)\frac{2\pi}{N-1}=\pi-\frac{2\pi k}{N-1}
$$

近似关系为 $\theta_{ROS}\approx\pi-\theta_{raw}$。这里存在索引量化、重复填充与分母差异，不能把近似关系当成每个原始点的精确角度。安装朝向仍由 `base_link → laser` 静态 TF 决定。

以 $N=720$ 为例，消息角度增量：

$$
\Delta\theta=\frac{2\pi}{719}=0.0087388\ \mathrm{rad}\approx0.500695^\circ
$$

补偿数组实际按 0.5° 网格索引，而发布按 $360/719$° 递增。索引 $k=360$ 的名义原始角度为 180°，消息索引为 359，发布角度约为 -0.25035°。在最后一格差异可接近 0.5°。可后续统一角度网格定义并用实车验证。

#### 7.3 无效数据处理

```cpp
float read_value = (float)nodes[i].dist_mm_q2 / 4.0f / 1000;
if (read_value == 0.0)
    scan_msg->ranges[i] = std::numeric_limits<float>::infinity();
else
    scan_msg->ranges[i] = read_value;
```

倒序分支写入 `ranges[node_count-1-i]`，同时对质量数组使用相同索引。Inf 表示无有效有限距离，不能直接认定该方向没有障碍物。驱动并未在这段代码中过滤全部超范围有限值，消费者应依据 `range_min`、`range_max` 做有效性判断。

#### 7.4 消息发布

```cpp
scan_pub = this->create_publisher<sensor_msgs::msg::LaserScan>(
    "scan", rclcpp::QoS(rclcpp::KeepLast(10)));
// publish_scan() 最后执行：
pub->publish(*scan_msg);
```

| 属性 | 配置 |
|---|---|
| 节点 | `/sllidar_node` |
| 话题（根命名空间） | `/scan` |
| 类型 | `sensor_msgs/msg/LaserScan` |
| History / Depth | KEEP_LAST / 10 |
| Reliability / Durability | RELIABLE / VOLATILE（普通 QoS 默认） |
| range_min | 0.05 m |
| range_max | 当前扫描模式返回的 max_distance |

队列深度 10 不是扫描频率；发布由采集循环驱动，而非固定 10 Hz 定时器。

示例消息（720 点、调用耗时 0.1 s、假设模式最大距离 12 m，仅节选）：

```yaml
header:
  frame_id: laser
angle_min: -3.14159265
angle_max: 3.14159265
angle_increment: 0.0087388
scan_time: 0.100
time_increment: 0.00013908
range_min: 0.05
range_max: 12.0
ranges: [1.25, 1.26, .inf, 2.35] # 仅节选
intensities: [47.0, 45.0, 0.0, 46.0]
```

### 8. 极坐标转换与二维点云

![极坐标与直角坐标](assets/27_polar_xy.svg)

`LaserScan` 发布的是距离数组和统一角度参数，并不直接输出 XY 点云。对于第 $i$ 个有效数据：

$$
r_i=\mathrm{ranges}[i],\qquad \theta_i=\theta_{min}+i\Delta\theta
$$

$$
x_i=r_i\cos\theta_i,\qquad y_i=r_i\sin\theta_i,\qquad z_i=0
$$

假设 ROS 角度为 45°、距离为 2 m：

$$
P_{laser}=(2\cos45^\circ,2\sin45^\circ,0)\approx(1.414,1.414,0)\ \mathrm m
$$

以下是用于自行实现扫描点转换的 C++ 示例，不是仓库已经存在的独立 PointCloud2 节点：

```cpp
for (size_t i = 0; i < msg->ranges.size(); ++i) {
    const float r = msg->ranges[i];
    if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max)
        continue;
    const float theta = msg->angle_min + i * msg->angle_increment;
    const float x = r * std::cos(theta);
    const float y = r * std::sin(theta);
    // 写入点 (x, y, 0)，后续可构造 PointCloud2
}
```

对于点云发布，应保留原始坐标系与合理时间戳；需要全局点云时通过 TF 转换，而不是仅修改 `frame_id`。

### 9. 雷达外参与 TF 坐标变换

![TF 链与安装外参](assets/28_tf_extrinsic.svg)

`map_start.launch.py` 和 `start_nv2.launch.py` 均创建静态 TF，将 `base_link` 连接至 `laser`。实际安装尺寸需重新测量确认。

$$
{}^{base}T_{laser}=
\begin{bmatrix}
1&0&0&0.10\\
0&1&0&0\\
0&0&1&0.15\\
0&0&0&1
\end{bmatrix}
$$

因此对于列向量齐次坐标：

$$
{}^{base}P={} ^{base}T_{laser}\ {}^{laser}P
=\begin{bmatrix}x_l+0.10\\y_l\\0.15\\1\end{bmatrix}
$$

完整 TF 链：

| 父坐标系 | 子坐标系 | 发布方 |
|---|---|---|
| map | odom | SLAM Toolbox（建图）或 AMCL（定位） |
| odom | base_link | chassis_bridge |
| base_link | laser | static_transform_publisher |

$$
{}^{map}P={} ^{map}T_{odom}\ {}^{odom}T_{base}\ {}^{base}T_{laser}\ {}^{laser}P
$$

#### 9.1 数值算例

若激光点的 ROS 角度为 45°，距离为 2 m，则雷达坐标为 $(1.414,1.414,0)$，底盘坐标为 $(1.514,1.414,0.15)$。设机器人在地图中的位姿为 $(3,2,90^\circ)$，则：

$$
\begin{bmatrix}x_m\\y_m\end{bmatrix}=
\begin{bmatrix}0&-1\\1&0\end{bmatrix}
\begin{bmatrix}1.514\\1.414\end{bmatrix}+
\begin{bmatrix}3\\2\end{bmatrix}
=\begin{bmatrix}1.586\\3.514\end{bmatrix}
$$

得到地图坐标 $(1.586,3.514,0.15)$ m。该算例假设机器人和地图 Z 轴一致、无滚转俯仰，且角度已按 ROS 约定转换。

### 10. SLAM、AMCL 与代价地图如何使用 /scan

```mermaid
flowchart LR
    A[LaserScan /scan] --> B[SLAM Toolbox]
    A --> C[AMCL]
    A --> D[Global / Local Costmap]
    E[底盘里程计和 TF] --> B
    E --> C
    B --> F[占据栅格地图]
    F --> C
    C --> G[map 到 odom 修正]
    D --> H[Nav2 规划与控制]
```

#### 10.1 SLAM Toolbox

利用里程计提供的运动先验和激光扫描匹配来估计相邻扫描间位姿，构建位姿图并优化地图。扫描匹配可以抽象为：

$$
T^*=\arg\min_T E(T)
$$

$E(T)$ 为一般意义的匹配误差，不是 SLAM Toolbox 内部优化器的完整实现公式。建图时输出 `/map` 和 `map → odom`；保存地图后可供 AMCL 使用。

#### 10.2 AMCL 似然场

已知地图条件下，AMCL 对粒子位姿假设计算激光终点，并利用终点到最近地图障碍的距离 $d$ 计算命中似然项：

$$
p_{hit}=\exp\left(-\frac{d^2}{2\sigma_{hit}^2}\right)
$$

当前 `sigma_hit=0.2` m。若 $d=0.2$ m，命中项为 $e^{-0.5}\approx0.6065$；若 $d=0.6$ m，命中项为 $e^{-4.5}\approx0.0111$。实际 AMCL 还包含随机测量项与多束聚合策略。

```yaml
scan_topic: "scan"
laser_model_type: "likelihood_field"
max_beams: 60
sigma_hit: 0.2
```

`max_beams` 用于选束/步长配置，并不要求每次精确处理 60 条有效激光束。原始距离 $r$ 与地图障碍距离 $d$ 是不同的物理量。

#### 10.3 Costmap 射线清除与障碍标记

![Costmap 射线标记及清除](assets/29_costmap_ray.svg)

当前全局障碍物层、局部体素层使用 `/scan`：

```yaml
scan:
  topic: /scan
  clearing: true
  marking: true
  raytrace_max_range: 3.0
  raytrace_min_range: 0.0
  obstacle_max_range: 2.5
  obstacle_min_range: 0.0
```

| 参数 | 意义 |
|---|---|
| clearing | 启用射线清除 |
| marking | 启用障碍标记 |
| raytrace_max_range | 清除范围上限 3 m |
| obstacle_max_range | 标记范围上限 2.5 m |

对于有效激光束，可以在雷达原点至终点方向追踪经过的栅格，并依据标记条件标注障碍终点。实际行为还受到传感器范围、地图边界、TF、层配置及无穷值处理方式影响。当前配置没有显式设置 `inf_is_valid`，不可将所有 Inf 当作可清除的长距离自由空间。

### 11. 时间戳、运动畸变与传感器同步

#### 11.1 当前时间处理

```cpp
start_scan_time = this->now();
op_result = drv->grabScanDataHq(nodes, count);
end_scan_time = this->now();
scan_duration = (end_scan_time - start_scan_time).seconds();
```

随后在 `publish_scan()` 中：

```cpp
scan_msg->header.stamp = start;
scan_msg->scan_time = scan_time;
scan_msg->time_increment = scan_time / (double)(node_count - 1);
```

假定 $N=720$、调用耗时 $T=0.1$ s，则：

$$
\Delta t=\frac{T}{N-1}=\frac{0.1}{719}\approx0.13908\ \mathrm{ms}
$$

但这个 $T$ 实际是 API 等待及复制耗时，不一定等于物理扫描周期；调用前的 ROS 时间也不一定等于首束真实采样时刻。SDK 已有 `grabScanDataHqWithTimeStamp()`，若改用它，需要先验证 SDK 时间基准、与 ROS 时间的映射及扫描起点语义，不能直接将微秒数写入 ROS 时间戳。

补偿数组包含复制值，并且数据可能倒序发布，`time_increment` 不能保证每个数组元素对应的真实物理采样时刻。高精度融合应保留原始点时间及角度顺序。

#### 11.2 运动畸变（Deskew）

![静止和运动时的扫描差异](assets/30_scan_distortion.svg)

一圈扫描需要时间。如果机器人平移速度 $v=0.4$ m/s、角速度 $\omega=1$ rad/s，扫描周期 $T=0.1$ s：

$$
\Delta s=vT=0.04\ \mathrm m,\qquad \Delta\psi=\omega T=0.1\ \mathrm{rad}\approx5.73^\circ
$$

例如距离为 2 m 的静态目标，单纯旋转误差造成的点位置偏差量级可达：

$$
e=2r\sin\frac{|\Delta\psi|}{2}=4\sin(0.05)\approx0.20\ \mathrm m
$$

这是两端姿态差的几何量级估计，不代表所有扫描点都具有这一误差。

去畸变的通用方法是依据每束采样时刻 $t_i$ 的传感器位姿，将点变换至同一参考时刻 $t_0$ 的雷达坐标系。以连续 `odom` 为固定参考系：

$$
{}^{laser(t_0)}P_i=\left({}^{odom}T_{laser(t_0)}\right)^{-1}
{}^{odom}T_{laser(t_i)}\ {}^{laser(t_i)}P_i
$$

当前雷达节点未实现基于 F407 里程计的逐点运动去畸变。实施前必须保证时钟同步、TF 可插值及采样时间可靠；仅使用当前补偿后的均匀数组时间估计可能引入额外误差。

### 12. 实车验证与调试

> 运行完整建图或导航 launch 前应架空车轮或可靠隔离运动输出。仓库中的 `chassis_cmd_topic` 尚未实现真正的速度话题重映射。

```bash
# 单独检查雷达节点、消息定义及 QoS
ros2 node info /sllidar_node
ros2 interface show sensor_msgs/msg/LaserScan
ros2 topic info /scan --verbose

# 实测发布周期、带宽与消息内容
ros2 topic hz /scan
ros2 topic bw /scan
ros2 topic echo /scan --once
ros2 topic echo /scan --field ranges --once
ros2 topic echo /scan --field angle_increment --once

# TF 安装外参与定位变换
ros2 run tf2_ros tf2_echo base_link laser
ros2 run tf2_ros tf2_echo odom laser
ros2 run tf2_ros tf2_echo map laser

# 记录数据以供离线分析
ros2 bag record /scan /odom /tf /tf_static
```

| 测试项目 | 方法 | 核查目标 |
|---|---|---|
| 串口连接 | 核对设备号、权限、启动日志 | 模式启动成功，无持续超时 |
| 静止测距 | 正前、左、后、右放置已知距离的目标 | 距离单位、方向和外参正确 |
| 消息数组 | 检查 ranges 和 intensities 长度 | 两者对应，角度增量与范围一致 |
| 扫描频率 | `ros2 topic hz /scan` | 记录实际频率与波动 |
| TF | RViz Fixed Frame 切换 laser、odom、map | 扫描方向及变换连续合理 |
| 运动畸变 | 静止与不同速度下扫描同一墙面 | 比较墙体偏移与点集弯曲 |
| 时序 | rosbag 比较 scan 与 odom、TF 时间 | 检查时钟、延迟及 TF 可用性 |
| Costmap | 隔离电机后移动障碍物 | 核对标记、清除与参数范围 |

### 13. 当前实现的局限与改进顺序

| 项目 | 源码现状 | 后续验证/改进 |
|---|---|---|
| 时间戳 | 使用 grabScanDataHq 调用前后 ROS 时间 | 验证 SDK 时间基准、真实扫描时刻 |
| 角度补偿 | 复制填充与索引覆盖 | 统一输出角度网格，统计无效与重复点 |
| 运动畸变 | 没有逐点去畸变 | 建立可靠时间同步与 TF 插值后处理 |
| 外参 | 使用 launch 固定值 | 测量并标定真实安装位置与朝向 |
| 失败处理 | 失败轮次不正常发布；部分无效数据单独处理 | 增加超时统计、数据质量诊断和恢复策略 |
| 内存分配 | 每圈申请、释放补偿数组 | 可复用预分配缓存，实测优化收益 |
| 频率 | scan_frequency 用于估算补偿倍率 | 用启动日志和实际发布频率核对 |
| 数据边界 | 角度/时间增量以 N-1 作分母 | 增加 count<=1 的防御检查 |

建议先核实雷达方向、外参、距离和数据频率，再处理时间同步；只有确认原始扫描质量后，再评估逐点去畸变、点云融合及建图效果。以上是静态分析的潜在改进点，并非已经复现的实车故障。

### 14. 核心公式与源码索引

| 物理量 | 公式 |
|---|---|
| DTOF 距离 | $d=c\Delta t/2$ |
| 每圈原始点数 | $N_{raw}\approx f_s/f_r$ |
| HQ 角度（度） | $\theta=90a/16384$ |
| HQ 距离（米） | $r=D/4000$ |
| 质量 | $I=\lfloor q/4\rfloor$ |
| 补偿数组长度 | $N_{out}=360M$ |
| 补偿索引 | $k=\lfloor M\theta\rfloor-o$ |
| LaserScan 角度增量 | $\Delta\theta=(\theta_{max}-\theta_{min})/(N-1)$ |
| 激光点角度 | $\theta_i=\theta_{min}+i\Delta\theta$ |
| 平面坐标 | $x=r\cos\theta,\ y=r\sin\theta$ |
| 运动位移与角度 | $\Delta s=vT,\ \Delta\psi=\omega T$ |

源码与规范：

- [sllidar_node.cpp](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/src/sllidar_ros2-main/src/sllidar_node.cpp)：采集、角度补偿、消息发布。
- [sl_lidar_cmd.h](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/src/sllidar_ros2-main/sdk/include/sl_lidar_cmd.h)：HQ 数据结构。
- [sl_serial_channel.cpp](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/src/sllidar_ros2-main/sdk/src/sl_serial_channel.cpp)：串口通信层。
- [sl_lidar_driver.cpp](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/src/sllidar_ros2-main/sdk/src/sl_lidar_driver.cpp)：测量回调与整圈缓存。
- [handler_normalnode.cpp](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/src/sllidar_ros2-main/sdk/src/dataunpacker/unpacker/handler_normalnode.cpp)：普通节点解包示例。
- [map_start.launch.py](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/src/sllidar_ros2-main/launch/map_start.launch.py)：建图及安装 TF。
- [start_nv2.launch.py](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/src/sllidar_ros2-main/launch/start_nv2.launch.py)：导航与定位启动。
- [nav2_real.yaml](https://github.com/KiloMing/automated-inspection-vehicle/blob/main/platforms/mecanum_f407/ros2_ws/config/nav2_real.yaml)：AMCL 和 Costmap 参数。
- [ROS 2 Jazzy LaserScan 消息定义](https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/LaserScan.html)：消息字段、单位及时间戳语义。

**总结：** 激光雷达提供环境观测，F407 提供自身运动估计，SLAM/AMCL 将扫描与坐标变换结合形成地图或全局定位，Nav2 计算控制命令，再由 F407 执行。激光数据的角度、时间及外参正确性，是这条闭环可靠工作的基础。

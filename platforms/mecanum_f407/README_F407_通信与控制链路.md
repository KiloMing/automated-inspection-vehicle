# STM32F407 麦克纳姆底盘：通信、控制与里程计

> 工程：`automated-inspection-vehicle/platforms/mecanum_f407`  
> 硬件：STM32F407VET6、四轮麦克纳姆底盘、HWT101、鲁班猫 RK3588、RPLIDAR C1  
> 软件：STM32 HAL、Keil MDK、ROS 2 Jazzy（导航配置标注）  
> 范围：依据仓库 main 分支已读取的核心源码进行静态分析；不包含此前 F103 差速版本。本次未编译、烧录或实测。所有示意图与计算例子均非实测数据。

## 1. 系统架构与完整通信链路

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

## 2. 源码目录与主运行链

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

## 3. 上电初始化与裸机调度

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

## 4. 硬件资源与电机输出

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

## 5. 下行通信：ROS 2 → F407

![串口双向通信](assets/03_serial.svg)

### 5.1 ROS2 发送端

`chassis_bridge_node.cpp` 订阅 `geometry_msgs/msg/Twist`，通过 `cmdCallback()` 保存 `linear.x`、`linear.y` 和 `angular.z`，逐轴限制为 ±1。`sendTimer()` 每 50ms 调用 `sendCommand()`，通过 Linux 非阻塞串口 `write()` 发送：

```text
[v,0.200,0.100,0.300]
```

单位分别是 m/s、m/s、rad/s。默认 `/dev/ttyUSB1`，115200 8N1。超过 300ms 没有新 ROS 速度指令，bridge 周期发送零速度；退出时尝试发送零速度。

### 5.2 F407 接收端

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

## 6. 麦克纳姆轮正逆运动学

![轮位与典型运动](assets/04_mecanum.svg)

车体坐标：X 向前、Y 向左、Yaw 逆时针为正。令 $K=L_x+L_y=0.195\ \mathrm m$，$L_x,L_y$ 分别是中心到轮轴的纵向和横向距离。

### 6.1 逆运动学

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

### 6.2 正运动学

$$v_x=\frac{v_A+v_B+v_C+v_D}{4},\quad v_y=\frac{-v_A+v_B+v_C-v_D}{4}$$

$$\omega_z=\frac{-v_A-v_B+v_C+v_D}{4K}$$

逆运动学计算目标；正运动学使用实际测得轮速，二者不能混为一谈。

## 7. 编码器测速与 PI 闭环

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

## 8. USART2：HWT101 航向处理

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

## 9. 里程计：车体速度转换为固定坐标位置

![坐标旋转](assets/08_rotation.svg)

F407 在启动归零时建立局部固定坐标系（随后 ROS 将其解释为 odom）。四轮正运动学获得车体速度，HWT101 提供航向。当前并非 IMU 加速度二次积分，也不是 EKF。

$$\begin{bmatrix}v_X\\v_Y\end{bmatrix}=\begin{bmatrix}\cos\theta_m&-\sin\theta_m\\\sin\theta_m&\cos\theta_m\end{bmatrix}\begin{bmatrix}v_x\\v_y\end{bmatrix}$$

$$X_{k+1}=X_k+(v_x\cos\theta_m-v_y\sin\theta_m)\Delta t$$

$$Y_{k+1}=Y_k+(v_x\sin\theta_m+v_y\cos\theta_m)\Delta t$$

其中 $\theta_m$ 是前后航向的最短角差中点（度转换为 rad）。当车体朝向 90°、沿车头以 0.2m/s 前进，odom 中的速度为 (0,0.2)m/s；10ms 增量为 (0,0.002)m。

`UpdateOdometry()` 用 IMU 航向直接设置 yaw，轮式 `actual.z` 并没有参与加权航向滤波。IMU 初始无效、连续性丢失或超过 300ms 未更新，会令 `pose.valid=0`，之后停止积分并持续上报 NaN。当前没有自动恢复原点的运行入口，且位置失效本身不触发停车。

## 10. 上行通信：24 字节二进制位姿帧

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

## 11. ROS2 桥接、数据解析与反馈闭环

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

## 12. 调试与风险检查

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

## 13. 核心调用速记

**执行链：** `/cmd_vel` → `cmdCallback` → `sendTimer` → `sendCommand` → USART3 → `Parse` → `Chassis_SetVelocity` → `Mecanum_Inverse` → `Mecanum_Limit` → `Mecanum_MpsToCounts` → 四轮 PI → `Motor_Set`。

**反馈链：** `MotorEncoder_ReadRaw` → `MotorEncoder_Delta` → `Mecanum_CountsToMps` → `Mecanum_Forward` → `UpdateOdometry`（HWT101 航向） → `SendPose` → `Bluetooth_SendAsync` → bridge `parseFrames` → `publishPose` / `publishOdometry` / `publishTF`。

## 14. 源码索引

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
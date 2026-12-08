# RPLIDAR C1：激光雷达数据采集、转换与 ROS 2 发布

> 工程：`automated-inspection-vehicle/platforms/mecanum_f407`  
> 硬件：RPLIDAR C1、鲁班猫 RK3588、STM32F407 麦克纳姆底盘  
> 软件：SLLIDAR SDK、ROS 2 Jazzy（导航配置标注）、SLAM Toolbox、Nav2  
> 范围：基于前次读取的仓库 main 分支驱动、SDK、启动文件及导航配置进行静态分析。厂商 SDK 与驱动为集成使用的现有代码。配图均为原理示意，算例为数学计算，未运行实车或采集真实扫描数据。

## 1. 系统架构与感知数据链路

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

## 2. 源码结构与当前参数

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

## 3. 激光测距与角度采样

### 3.1 DTOF 测距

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

### 3.2 扫描频率、采样频率和角分辨率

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

## 4. SDK 初始化、异步接收与整圈缓存

### 4.1 节点初始化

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

### 4.2 数据解包及缓存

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

### 4.3 普通测量节点解包示例

`handler_normalnode.cpp` 的普通节点处理器逐字节检查同步位与校验位，将普通节点转换成 HQ 格式，以下为关键代码摘录：

```cpp
hqNode.angle_z_q14 =
    (((node->angle_q6_checkbit) >> RPLIDAR_RESP_MEASUREMENT_ANGLE_SHIFT) << 8) / 90;
hqNode.dist_mm_q2 = node->distance_q2;
hqNode.flag = node->sync_quality & RPLIDAR_RESP_MEASUREMENT_SYNCBIT;
```

普通节点处理器只是 SDK 多种解包路径之一；具体使用哪个处理器取决于设备的实际响应类型。本次没有串口抓包，因此不声称已验证 C1 当前在线数据帧的类型和内容。

## 5. HQ 数据结构与定点数转换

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

### 5.1 角度转换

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

### 5.2 距离转换与质量

```cpp
float read_value = (float)nodes[i].dist_mm_q2 / 4.0f / 1000;
scan_msg->intensities[i] = (float)(nodes[i].quality >> 2);
```

$$
r_{mm}=\frac{D}{4},\qquad r_m=\frac{D}{4000},\qquad I=\left\lfloor\frac{q}{4}\right\rfloor
$$

若 $D=8000$，$q=188$，则 $r_m=2$ m，$I=47$。距离编码量化单位为 0.25 mm，不代表实际测距精度。`intensities` 保存的是厂商定义的质量数据，不是标定后的物理反射率。

## 6. 整圈采集、排序与角度补偿

### 6.1 获取扫描数据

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

### 6.2 计算补偿倍率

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

### 6.3 角度索引映射与复制填充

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

## 7. LaserScan 消息转换与坐标约定

### 7.1 标准消息字段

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

### 7.2 扫描角度与数组方向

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

### 7.3 无效数据处理

```cpp
float read_value = (float)nodes[i].dist_mm_q2 / 4.0f / 1000;
if (read_value == 0.0)
    scan_msg->ranges[i] = std::numeric_limits<float>::infinity();
else
    scan_msg->ranges[i] = read_value;
```

倒序分支写入 `ranges[node_count-1-i]`，同时对质量数组使用相同索引。Inf 表示无有效有限距离，不能直接认定该方向没有障碍物。驱动并未在这段代码中过滤全部超范围有限值，消费者应依据 `range_min`、`range_max` 做有效性判断。

### 7.4 消息发布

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

## 8. 极坐标转换与二维点云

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

## 9. 雷达外参与 TF 坐标变换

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

### 9.1 数值算例

若激光点的 ROS 角度为 45°，距离为 2 m，则雷达坐标为 $(1.414,1.414,0)$，底盘坐标为 $(1.514,1.414,0.15)$。设机器人在地图中的位姿为 $(3,2,90^\circ)$，则：

$$
\begin{bmatrix}x_m\\y_m\end{bmatrix}=
\begin{bmatrix}0&-1\\1&0\end{bmatrix}
\begin{bmatrix}1.514\\1.414\end{bmatrix}+
\begin{bmatrix}3\\2\end{bmatrix}
=\begin{bmatrix}1.586\\3.514\end{bmatrix}
$$

得到地图坐标 $(1.586,3.514,0.15)$ m。该算例假设机器人和地图 Z 轴一致、无滚转俯仰，且角度已按 ROS 约定转换。

## 10. SLAM、AMCL 与代价地图如何使用 /scan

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

### 10.1 SLAM Toolbox

利用里程计提供的运动先验和激光扫描匹配来估计相邻扫描间位姿，构建位姿图并优化地图。扫描匹配可以抽象为：

$$
T^*=\arg\min_T E(T)
$$

$E(T)$ 为一般意义的匹配误差，不是 SLAM Toolbox 内部优化器的完整实现公式。建图时输出 `/map` 和 `map → odom`；保存地图后可供 AMCL 使用。

### 10.2 AMCL 似然场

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

### 10.3 Costmap 射线清除与障碍标记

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

## 11. 时间戳、运动畸变与传感器同步

### 11.1 当前时间处理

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

### 11.2 运动畸变（Deskew）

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

## 12. 实车验证与调试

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

## 13. 当前实现的局限与改进顺序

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

## 14. 核心公式与源码索引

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
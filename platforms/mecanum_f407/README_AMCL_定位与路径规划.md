# ROS 2 Nav2：AMCL 定位、全局路径规划与局部路径跟踪

> 工程：`automated-inspection-vehicle/platforms/mecanum_f407/ros2_ws`  
> 平台：RK3588 + STM32F407 麦克纳姆底盘 + RPLIDAR C1  
> 本文依据 `nav2_real.yaml`、启动文件、直线规划器与 bridge 实际源码，并参考 Nav2 Jazzy 官方实现。未编译或实车验证，插图为原理示意/简化算法计算，不是实车地图或测试曲线。

## 1. 当前技术路线与导航调用链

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

### 启动文件

| 文件 | 功能 |
|---|---|
| `map_start.launch.py` | 启动底盘、雷达、静态 TF、SLAM Toolbox、RViz |
| `start_nv2.launch.py` | 启动底盘、雷达、静态 TF 与 Nav2 bringup |
| `config/nav2_real.yaml` | 当前导航参数 |
| `maps/my_map.yaml` | 保存地图的分辨率、原点等信息 |
| `src/mecanum_straight_planner/src/straight_line_planner.cpp` | 自定义全局规划插件 |

导航启动传入 `slam=False`、`use_localization=True`、`autostart=true`、`use_sim_time=false`，3 秒延迟启动 Nav2。F407 静止归零需 5 秒，不能假定延迟 3 秒后 TF 一定可用；应检查有效里程计与生命周期状态。默认路径仍指向 `/home/cat/mecanumws/`，实际部署路径必须一致。

## 2. AMCL 与坐标系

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

## 3. 粒子滤波：AMCL 的数学基础

### 3.1 贝叶斯估计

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

### 3.2 OmniMotionModel：为什么适合麦克纳姆轮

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

## 4. 激光似然场与权重计算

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

## 5. KLD 自适应采样与 AMCL 更新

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

## 6. 地图与代价地图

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

## 7. 全局路径规划：Navfn 与 Dijkstra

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

### 7.1 图搜索原理

将可通行栅格抽象为图节点，边权重由距离和通行代价决定。Dijkstra 维护起始节点到候选节点的累计代价，并进行松弛：

$$g(v)\leftarrow\min\{g(v),g(u)+c(u,v)\}$$

A* 引入到目标的启发函数：

$$f(n)=g(n)+h(n)$$

四邻域单位代价的简化模型可采用曼哈顿距离 $h=|x-x_g|+|y-y_g|$；实际 Navfn 采用导航势场传播与路径提取，不是简单的四邻域父指针回溯。Dijkstra 在当前配置启用，A* 仅作为算法对照。

![搜索对比](assets/17_search.svg)

图中使用同一张人工栅格地图、单位代价、四邻域、相同起终点，运行真实的简化 Dijkstra/A* 搜索；节点数仅代表该教学实验，不是 Navfn 性能测试。

### 7.2 运行调用链

```text
RViz Nav2 Goal → /navigate_to_pose (Action)
 → bt_navigator → ComputePathToPose
 → /compute_path_to_pose (Action) → planner_server
 → GridBased / NavfnPlanner::createPlan()
 → 势场传播 → 路径提取 → nav_msgs/msg/Path (/plan)
 → FollowPath (Action) → controller_server
```

全局规划器输出 map 坐标系的一组 `PoseStamped`，不是车轮 PWM，也不是一组速度指令。`tolerance=0.5` 允许在目标不可达情况下搜索邻近可达点；`allow_unknown=true` 允许规划经过未知区域，需结合安全策略验证。

## 8. 自定义 StraightLinePlanner 插件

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

## 9. 局部路径跟踪：Regulated Pure Pursuit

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

## 10. 从路径点到 F407 的计算链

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

## 11. 关键节点、话题及启动调试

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

## 12. 当前配置的问题与验证方向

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

## 13. 源码与官方资料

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
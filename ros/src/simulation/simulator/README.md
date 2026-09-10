# PM01 Gazebo 仿真器

面向 `pm01_lidar_v1` 的 ROS 2 Humble 与 Gazebo Classic 仿真，包含兼容 DART 的 Mid360 GPU 射线传感器和 IMU。

## 依赖

```bash
sudo apt install \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-xacro
```

## 构建与启动

本包随仓库仿真工作空间一起编译。在 `ros/` 下：

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build \
  --base-paths src/simulation src/deployment/Super-LIO-ros2 src/deployment/livox \
  --build-base build/simulation \
  --install-base install/simulation \
  --packages-up-to simulator \
  --symlink-install
source install/simulation/setup.bash
ros2 launch simulator pm01_gazebo.launch.py
```

Launch 参数包括 `gui`、`world`、`x`、`y`、`z`、`yaw` 以及 `gazebo_master_uri`。例如无头运行可设 `gui:=false`。默认 `empty.world` 是 15 m 围栏测试场；`ground.world` 对应 SDK `ground.xml` 的迷宫障碍场：

```bash
ros2 launch simulator pm01_gazebo.launch.py world:=ground.world
```

Gazebo 先以暂停状态启动，开始发布 SDK 标称站立姿态，再解除暂停，以便 controller manager 激活两个控制器。

## Mid360 话题

激光雷达、其集成 IMU 以及躯干策略 IMU 默认开启：

- `/livox/lidar/pointcloud` — `sensor_msgs/msg/PointCloud2`，10 Hz，
  坐标系 `livox_frame`。
- `/livox/lidar` — `livox_ros_driver2/msg/CustomMsg`，由标准点云生成，供 Super-LIO 兼容使用。
- `/livox/imu` — `sensor_msgs/msg/Imu`，200 Hz，坐标系 `imu_link`。
- `/pm01/imu` — `sensor_msgs/msg/Imu`，200 Hz，坐标系 `LINK_TORSO_YAW`；
  供行走策略使用。

GPU 射线后端独立于 DART 的碰撞射线实现；后者在 Gazebo Classic 中会返回空扫描。需要最大仿真吞吐时，可关闭激光雷达：

```bash
ros2 launch simulator pm01_gazebo.launch.py enable_lidar:=false
```

`lidar_update_rate`、`lidar_horizontal_samples` 与 `lidar_vertical_samples` 用于调节扫描频率和密度。将 `lidar_visualize:=true` 可在 Gazebo 客户端中显示射线。

## SDK PD 目标话题

发布 24 个关节的绝对位置，单位为弧度：

```bash
ros2 topic pub --once \
  /pm01_sdk_pd_controller/commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [-0.06, 0.0, 0.0, 0.12, -0.06, 0.0, -0.06, 0.0, 0.0, 0.12, -0.06, 0.0, 0.0, 0.0, 0.15, 0.0, -0.25, 0.0, 0.0, -0.15, 0.0, -0.25, 0.0, 0.0]}"
```

数组顺序为：

1. `J00_HIP_PITCH_L` 至 `J05_ANKLE_ROLL_L`
2. `J06_HIP_PITCH_R` 至 `J11_ANKLE_ROLL_R`
3. `J12_WAIST_YAW`
4. `J13_SHOULDER_PITCH_L` 至 `J17_ELBOW_YAW_L`
5. `J18_SHOULDER_PITCH_R` 至 `J22_ELBOW_YAW_R`
6. `J23_HEAD_YAW`

指令使用 URDF 关节坐标约定。不要套用原生 SDK 的物理电机 `sign` 映射。

Gazebo 使用 DART 物理引擎，步长 500 Hz；ODE 的直接世界 LCP 求解器在该步长下对这种带接触的多刚体模型数值不稳定。自定义 ros2_control 控制器同样以 500 Hz 运行，控制律与原生 runner 的底层输出相同：

```text
effort = kp * (q_des - q) - kd * qd
```

每个力矩会按对应 URDF 电机限位裁剪。肘偏航关节惯量包含物理转子张量近似，对应参考 MuJoCo 模型中反射后的 `0.039175 kg m^2` 作动器电枢惯量；省略该项时，这些低惯量关节在 SDK 增益下会数值不稳定。

## 关节状态话题

关节状态广播器发布 `sensor_msgs/msg/JointState`：

```bash
ros2 topic echo /joint_states
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

全部 24 个驱动关节均提供 `position` 与 `velocity`。Gazebo 还会导出力矩状态接口。

## 完整状态复位

可随时恢复启动时的世界位姿、清零基座与连杆速度、将全部 24 个关节设为 SDK 站立位置，并同步正在运行的 SDK PD 控制器：

```bash
ros2 service call /pm01/reset_stand std_srvs/srv/Empty "{}"
```

复位服务将 launch 的 `x`、`y`、`z`、`yaw` 作为默认世界位姿。替换状态期间 Gazebo 物理会暂停，完成后自动恢复。

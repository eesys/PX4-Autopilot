# 路线图

目的是学会 `main` 的源码。每一步只做一件事：先读这一步列出的上游文件，再写能测的最小行为，最后在这里记下保住了什么、先放下了什么。先放下的部分是欠账，后面的步骤要补回。全部补完时，这棵树的源码与 `main` 完全一致。下一步另开一轮。

上游检出：`../PX4-Autopilot`（`main`）。

## 1. 最小 uORB（这一刀）

对照：

- `platforms/common/uORB/uORB.h`
- `platforms/common/uORB/Publication.hpp`
- `platforms/common/uORB/Subscription.hpp`
- `platforms/common/uORB/uORBDeviceNode.hpp`（`copy`，`o_queue == 1`）
- `platforms/common/uORB/uORBDeviceNode.cpp`（`write`、`get_initial_generation`）
- `platforms/common/uORB/uORBManager.cpp`（`orb_data_copy`）

保住的行为：

- 每种消息一个进程内共享节点，对应上游的 `orb_metadata` / `ORB_ID`
- `publish` 按字节拷贝结构体，generation 是单调的发布次数
- 队列深度为 1：落后的订阅者读到最新一份，漏掉的次数留在 generation 差值里
- 每个 `Subscription` 记自己的 generation
- `update()` 只在有新发布时拷贝；`copy()` 在已发布过后总能拿到最新一份，并把订阅者追到当前 generation
- 后创建的订阅者仍能读到已经发布的最新一份；有数据时初始 generation 是当前值减 1

代码只放在 `main` 已有的路径里：`uORB.h`、`Publication.hpp`、`Subscription.hpp`、`uORBDeviceNode.hpp`。类名是 `DeviceNode`。测试在 `platforms/common/uORB/uORB_tests/`，入口是 `uorb_tests_main`。

先放下：

- 多实例话题、`o_queue > 1`、`SubscriptionCallback` / `WorkItem`、`/obj` 设备节点、`.msg` 代码生成、原子操作和节点锁。闭环先放在一个线程里
- `DeviceNode` 不继承 `cdev::CDev`，`publish_data` 代替带 `filp` 的 `write`
- 每种 C++ 类型一个节点，代替 `orb_metadata` / `ORB_ID`
- 同目录其余文件还没建。`write` 和 `orb_data_copy` 的行为先写在上面的头文件里
- `uORB_tests_main.cpp` 末尾的主机 `main` 只转发到 `uorb_tests_main`
- 根 `CMakeLists.txt` 先把 `PX4_TESTING` 打开；`add_subdirectory(platforms)` 没有 `EXCLUDE_FROM_ALL`；用 `include(CTest)` 和 `add_test` 让 README 里的 `ctest` 能跑
- `cmake/px4_add_module.cmake` 先把 `MAIN` 编成可执行文件。`main` 上它编的是名为 `MODULE` 的静态库
- `platforms/common/CMakeLists.txt` 和 `platforms/common/uORB/CMakeLists.txt` 只有进入子目录的那几行，库本身还没建

## 2. 闭环用的结构体

对照：

- `msg/versioned/VehicleAttitude.msg`（Hamilton 四元数，FRD 到 NED）
- `msg/versioned/VehicleAttitudeSetpoint.msg`
- `msg/versioned/VehicleAngularVelocity.msg`
- `msg/VehicleRatesSetpoint.msg` 或对应的 versioned 文件
- `msg/VehicleTorqueSetpoint.msg`
- `msg/VehicleThrustSetpoint.msg` 或对应的 versioned 文件
- `msg/versioned/ActuatorMotors.msg`
- `msg/versioned/VehicleStatus.msg`（`ARMING_STATE_DISARMED = 1`，`ARMING_STATE_ARMED = 2`）
- `msg/VehicleControlMode.msg`

保住的行为：

- 这九个消息在 `main` 的路径上。头文件生成到 `build/uORB/topics`，包含方式是 `<uORB/topics/*.h>`，别名是 `px4::msg::...`
- `vehicle_attitude.q`：Hamilton 四元数，顺序 `(w, x, y, z)`，表示 FRD 机体到 NED
- `vehicle_attitude_setpoint`：`q_d`，以及 `thrust_body`（多旋翼里 z 轴负向是油门需求）
- `vehicle_angular_velocity.xyz`：FRD 角速度，单位 rad/s
- `vehicle_rates_setpoint`：`roll`、`pitch`、`yaw`，以及 `thrust_body`
- `vehicle_torque_setpoint.xyz`、`vehicle_thrust_setpoint.xyz`
- `actuator_motors`：`NUM_CONTROLS = 12`，`control` 里的 NaN 表示上锁停转
- `vehicle_status`：`ARMING_STATE_DISARMED = 1`，`ARMING_STATE_ARMED = 2`
- `vehicle_control_mode`：`flag_armed`、`flag_control_attitude_enabled`、`flag_control_rates_enabled`、`flag_control_allocation_enabled`
- 这些结构体经现有的 `Publication` / `Subscription` 按字节拷贝

先放下：

- `VehicleAttitude`：`MESSAGE_VERSION`、`timestamp_sample`、`delta_q_reset`、`quat_reset_counter`、`TOPICS`
- `VehicleAttitudeSetpoint`：`MESSAGE_VERSION`、`yaw_sp_move_rate`、`TOPICS`
- `VehicleAngularVelocity`：`MESSAGE_VERSION`、`timestamp_sample`、`xyz_derivative`、`TOPICS`
- `VehicleRatesSetpoint`：`MESSAGE_VERSION`、`reset_integral`。`main` 上这个文件在 `msg/versioned/`
- `VehicleTorqueSetpoint`、`VehicleThrustSetpoint`：`timestamp_sample`、`TOPICS`
- `ActuatorMotors`：`MESSAGE_VERSION`、`timestamp_sample`、`reversible_flags`、`ACTUATOR_FUNCTION_MOTOR1`
- `VehicleStatus`：`MESSAGE_VERSION`，以及 `timestamp` 和 `arming_state` 以外的字段
- `VehicleControlMode`：上面四个标志以外的标志
- `Tools/msg/px_generate_uorb_topic_files.py` 不跑 EmPy 模板：字段按文件顺序，不加 padding，不生成 `ORB_DECLARE`、`msg.cpp`、`uORBTopics`、IDL
- `TOPICS` 别名还没有。一种 C++ 类型仍是一个节点
- `msg/CMakeLists.txt` 只列出这九个文件，不建 `uorb_msgs`

## 3. 固定步长的单线程调度

对照：

- `platforms/common/include/px4_platform_common/px4_work_queue/WorkItem.hpp`（`Run`）
- `platforms/common/include/px4_platform_common/px4_work_queue/WorkQueue.hpp`（`Run` 按队列调用）
- `platforms/common/uORB/SubscriptionCallback.hpp`（`SubscriptionCallbackWorkItem::call` 里 `ScheduleNow`）
- `src/modules/mc_att_control/mc_att_control.hpp`（`_vehicle_attitude_sub` 唤醒姿态环）

保住的行为：

- `WorkItem::Run(float dt)` 是模块的一步
- `WorkQueue::Add` 按调用顺序记下模块
- `WorkQueue::Run(dt)` 在调用它的线程上按这个顺序各调用一次，每个模块拿到同一次传入的 `dt`
- 后 `Add` 的模块从下一次 `Run` 起排在末尾
- 测试在 `platforms/common/px4_work_queue/test/`，入口是 `wqueue_test_main`

先放下：

- 上游的 `Run()` 没有 `dt` 参数。模块自己用 `hrt` 算周期
- `SubscriptionCallbackWorkItem` 还没建。姿态发布不会 `ScheduleNow()`，没有工作队列线程、锁、信号量
- 没有 `ScheduleNow` / `ScheduleClear`、按名字排序、多条 `WorkQueue`、`hrt`、lockstep
- `WorkItem.cpp`、`WorkQueue.cpp` 还没建。行为写在上面两个头文件里
- `wqueue_test.h` 还不是 `WQueueTest`。`wqueue_main.cpp` 末尾的主机 `main` 只转发到 `wqueue_test_main`
- `platforms/common/CMakeLists.txt` 仍没有 `px4_platform` 库。`px4_work_queue/CMakeLists.txt` 还没编那个库
- 根 `CMakeLists.txt` 用 `add_test` 跑 `wqueue_test`。`main` 不这么做

## 4. 刚体机体

对照：

- `src/modules/simulation/simulator_sih/sih.hpp`
- `src/modules/simulation/simulator_sih/sih.cpp`（`equations_of_motion`：四元数乘角速度增量，角速度加角加速度乘 `dt`）

保住的行为：

- `Sih` 是一个 `WorkItem`。每拍读取 `vehicle_torque_setpoint` 和 `vehicle_thrust_setpoint`
- 质量和对角惯量都是 1。拧力直接变成角加速度，拉力先转到 NED 再积分成速度
- 用本拍开始时的角速度更新四元数 `q`（机体到 NED），再更新角速度
- 发布 `vehicle_attitude` 和 `vehicle_angular_velocity`
- 开环：常值滚转拧力让 `xyz[0]` 一拍比一拍大，姿态离开单位四元数。向上的拉力（机体 Z 为负）让 NED 的向下速度变负
- 测试编成可执行文件 `simulator_sih`

先放下：

- 重力、空气动力、地面、`w × Iw`、惯量不是单位阵、位置和经纬高
- 不接 Gazebo。不发布 `vehicle_local_position`；NED 速度只留在 `velocity_ned()`
- `Sih` 继承 `WorkItem`，上游是 `ModuleBase`，自己的循环里算 `dt`
- 传感器、噪声、执行器模型、参数、失效注入都没有
- `src/` 的 CMake 只为了走进 `simulator_sih`。上游由板级构建进入整个 `src`

## 5. 姿态环

对照：

- `src/modules/mc_att_control/AttitudeControl/AttitudeControl.hpp`
- `src/modules/mc_att_control/AttitudeControl/AttitudeControl.cpp`（`update`：四元数误差到机体角速度设定）
- `docs/en/concept/navigation_terminology.md`（NED、FRD、航向）

保住的行为：

- `setAttitudeSetpoint` 保存长度归一后的目标四元数。长度小于 `1e-3` 或不是有限数时返回 false，沿用上一份
- `update` 先把目标里的偏航误差乘上 `yaw_weight`（0 到 1），再算从当前姿态到这个目标的误差四元数
- 误差取实部非负的那个代表（`q` 和 `-q` 给出同一个目标转速），乘 2 得到转轴方向的误差，再逐轴乘比例增益
- 输出按 `setRateLimit` 限制。三个数是机体 FRD 的滚转、俯仰、偏航目标转速
- `yaw_weight` 大于 `1e-4` 时，存下来的偏航增益再除以这个权重，所以纯偏航时输出仍约等于「偏航角 × 传入的增益」
- 测试编成可执行文件 `attitude_control`

先放下：

- 二阶参考模型、`yawspeed_setpoint` 前馈、`adaptAttitudeSetpoint`
- `AttitudeControlMath.hpp`、`mc_att_control` 模块本身（摇杆、参数、`WorkItem`、发布 `vehicle_rates_setpoint`）
- 接口用 `float` 数组。上游用 `matrix::Quatf` 和 `matrix::Vector3f`，`src/lib/matrix` 还没进这棵树
- 上游把 `AttitudeControl` 编成静态库，用 gtest。这里编成带主机 `main` 的可执行文件

## 6. 角速度环

对照：

- `src/lib/rate_control/rate_control.hpp`
- `src/lib/rate_control/rate_control.cpp`（`update`：转速误差到机体力矩）
- `src/modules/mc_rate_control/MulticopterRateControl.cpp`（调用 `RateControl::update`，再发布力矩和推力）

保住的行为：

- 转速误差是目标转速减当前转速，三轴分开
- 力矩 = 比例 × 误差 + 已存积分 − 微分 × 角加速度 + 前馈 × 目标转速
- 积分在写出本拍力矩之后才累加，所以本拍用的是上一拍留下的积分。累加值夹在 `setIntegratorLimit` 里。默认上限是 0
- `landed` 为真时不累加积分
- 测试编成可执行文件 `rate_control`

先放下：

- 分配器饱和时停止积分、大误差时缩小积分、`getRateControlStatus`
- `mc_rate_control` 模块本身：特技杆、增益压缩、偏航力矩低通、发布 `vehicle_torque_setpoint` 和 `vehicle_thrust_setpoint`
- 接口用 `float` 数组。上游用 `matrix::Vector3f`
- 上游把 `RateControl` 编成静态库，用 gtest。这里编成带主机 `main` 的可执行文件

## 7. Quad-X 混控

对照：

- `src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessMultirotor.hpp`（多旋翼把螺旋桨交给 `ActuatorEffectivenessRotors`）
- `src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessRotors.cpp`（`computeEffectivenessMatrix`：位置叉乘推力轴，再减去桨的偏航力矩）
- `ActuatorEffectivenessRotorsTest.cpp` 里的 `QuadrotorX` 几何

保住的行为：

- 四个电机，顺序是前右、后左、前左、后右。位置是 FRD 的 `(±1, ±1, 0)`，推力轴朝上 `(0, 0, -1)`，偏航力矩系数是 `±0.05`
- 效力矩阵每一列是该电机产生的滚转、俯仰、偏航力矩和三轴拉力
- `allocate` 把滚转、俯仰、偏航和机体 Z 拉力摊到四个电机上。这四行互相垂直，所以一项需求不带动另一项
- 纯滚转力矩让每条对角线上的两个电机一正一负，四个电机之和为 0
- 向上的拉力（机体 Z 为 -1）让四个电机同为 0.25
- 测试编成可执行文件 `actuator_effectiveness_rotors`

先放下：

- `ActuatorEffectivenessMultirotor` 类、其它机型、倾转、参数
- 顺序去饱和、电机上下限、不可反转的桨、控制分配模块和 `actuator_motors` 发布
- 接口用 `float` 数组。上游用 `matrix::Matrix` 和 `Geometry`
- 上游编成库并用 gtest。这里编成带主机 `main` 的可执行文件

## 8. 最小 commander

对照：

- `src/modules/commander/Commander.hpp`（`isArmed`）
- `src/modules/commander/Commander.cpp`（构造时写成 `ARMING_STATE_DISARMED`，`arm` 写成 `ARMING_STATE_ARMED`，`disarm` 写回上锁，`updateControlMode` 把 `flag_armed` 设成 `isArmed()`）
- `src/lib/mixer_module/mixer_module.cpp`（`output_limit_calc`：没解锁时输出用各通道的上锁值）
- `src/modules/control_allocator/ControlAllocator.cpp`（发布 `actuator_motors`，空着的槽写成 `NaN`）

保住的行为：

- `Commander` 构造出来是上锁。`arming_state` 是 `ARMING_STATE_DISARMED`，`isArmed()` 为 false
- `isArmed()` 就是 `arming_state == ARMING_STATE_ARMED`
- `arm()` 切到解锁，`disarm()` 切回上锁。两次都会发布 `vehicle_status`，并把 `vehicle_control_mode.flag_armed` 设成 `isArmed()`
- `publishMotors` 收到四个 Quad-X 指令。上锁时这四个数写成 0。解锁时原样写入 `actuator_motors` 的前四个槽。其余八个槽是 `NaN`
- 测试编成可执行文件 `commander`

先放下：

- `isArmed`、`arm`、`disarm` 在上游是私有的。`arm` 先做预检，油门不在安全位置或健康检查不过就拒绝。`disarm` 在空中默认拒绝，并返回 `transition_result_t`
- 没有上锁原因、`actuator_armed`、飞行模式、失效保护、回家点
- `flag_control_attitude_enabled`、`flag_control_rates_enabled`、`flag_control_allocation_enabled` 保持 false。上游按导航状态填写
- 没有 `hrt`，`timestamp` 保持 0
- 电机闸门写在 `Commander::publishMotors`。上游由 `control_allocator` 发布混控结果，停着的槽是 `NaN`；`MixingOutput` 在 `actuator_armed.armed` 为假时改用各通道的上锁值，那个数来自参数
- `Commander` 不是 `ModuleBase`，没有自己的循环
- 上游把 commander 编成静态库。这里编成带主机 `main` 的可执行文件
- `src/modules/CMakeLists.txt` 只为了走进 commander

## 9. 闭环验收

对照：

- `src/modules/mc_att_control/mc_att_control_main.cpp`（`Run`：姿态控制打开时，用 `vehicle_attitude_setpoint` 设目标，`AttitudeControl::update` 后发布 `vehicle_rates_setpoint`，并带上 `thrust_body`）
- `src/modules/mc_rate_control/MulticopterRateControl.cpp`（`Run`：角速度控制打开时，`RateControl::update` 后发布 `vehicle_torque_setpoint` 和 `vehicle_thrust_setpoint`）
- `src/modules/simulation/simulator_sih/sih.cpp`（`integrate`：机体吃上一拍的拧力和拉力）

保住的行为：

- `MulticopterAttitudeControl`、`MulticopterRateControl`、`Sih` 都是 `WorkItem`
- 登记顺序是机体、姿态环、角速度环。同一拍里机体先用上一拍留下的拧力积分，再发布姿态和转速；姿态环和角速度环随后发布这一拍的新指令
- `flag_control_attitude_enabled` 为假时，姿态环不发布。为真时，把当前姿态相对目标的误差写成 `vehicle_rates_setpoint`，并把姿态设定里的 `thrust_body` 抄进去
- `flag_control_rates_enabled` 为假时，角速度环不发布。为真时，把转速误差写成 `vehicle_torque_setpoint`，并把 `thrust_body` 写成 `vehicle_thrust_setpoint`
- 滚转、俯仰的姿态增益是 4，偏航是 2，转速上限是 3、3、1 rad/s。角速度环的比例增益是 4、4、2，积分和微分是 0
- 初始滚转 0.4 rad，目标四元数是水平 `(1, 0, 0, 0)`。`dt` 是 0.01 秒，4 秒后机腹轴和地理向下的夹角小于 0.02 rad，三轴转速的绝对值小于 0.02 rad/s
- 这项检查在 `simulator_sih` 里，排在原来的开环测试之后

先放下：

- 增益和转速上限写死。上游从 `MC_ROLL_P`、`MC_ROLLRATE_P` 这类参数读
- 不读摇杆，不自己生成姿态设定。没有参考模型、偏航前馈、增益压缩、偏航力矩低通、电池缩放
- 角加速度当成 0。上游用 `vehicle_angular_velocity.xyz_derivative`。积分增益是 0，所以落不落地不影响这条回路
- 混控和上锁闸门不在这条回路里。机体仍积分 `vehicle_torque_setpoint` 和 `vehicle_thrust_setpoint`。上游的 SIH 读 `actuator_outputs`
- 没有重力。拉力只改速度，不把歪着的飞机往侧面推
- `flag_armed` 和 `flag_control_allocation_enabled` 这一轮没有模块去读
- 两个控制模块不是 `ModuleBase`，`Run` 带 `dt`，没有 `SubscriptionCallback`。它们编进 `simulator_sih`，不是各自的静态库
- `set_attitude` 只给测试设初始滚转。上游 SIH 没有这个入口

第一阶段到此为止。位置环、EKF2、摇杆、参数、NuttX、驱动、Gazebo 锁步，以及前面各步先放下的部分，继续按同样的方式补回，直到源码与 `main` 完全一致。

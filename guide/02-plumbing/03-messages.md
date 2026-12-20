# 消息文件

同一份「姿态长什么样」要同时满足几处：飞控里的 C 结构体、飞行日志里的字段名、ROS 2 里的消息类型。PX4 把字段写在 `msg/` 目录的 `.msg` 文件里，构建时再生成各处要用的代码。源码树不保存生成结果。

学习树上现在只生成了 C++ 头文件，出现在 `build/uORB/topics/`，例如：

```cpp
#include <uORB/topics/vehicle_attitude.h>
```

结构体叫 `vehicle_attitude_s`。`px4::msg::VehicleAttitude` 是同一个类型的另一个名字，方便按 `.msg` 的文件名来写。

编辑器若报找不到这些头文件，先完成一次构建。生成物在 `build/` 里。红线还在时，在命令面板执行 **clangd: Restart language server**。

这一阶段每个消息留下的字段：

| 消息 | 可以把它读成 |
| --- | --- |
| `vehicle_attitude` | 现在的姿态。`q` 是 [坐标和转动](../01-picture/03-frames.md) 里的四个数 |
| `vehicle_attitude_setpoint` | 想要的姿态 `q_d`，外加一份油门 `thrust_body` |
| `vehicle_angular_velocity` | 现在绕三轴转得多快 |
| `vehicle_rates_setpoint` | 希望转多快，外加油门 |
| `vehicle_torque_setpoint` | 希望施加的拧力 |
| `vehicle_thrust_setpoint` | 希望的拉力。某一轴是 `NaN` 时，影响该轴的电机停下 |
| `actuator_motors` | 最多 12 个电机指令。`NaN` 表示那个电机停转 |
| `vehicle_status` | 上锁还是解锁，常量见 [电机和上锁](../01-picture/05-motors.md) |
| `vehicle_control_mode` | 各段计算这一拍开不开 |

每个消息还有 `timestamp`，表示系统启动后过了多少微秒。上游用它给数据盖时间，也用来算两拍之间隔了多久。简易机体用传入的 `dt` 累加这个时间。Commander 还没有时钟，它发出的 `timestamp` 是 0。

每个 `.msg` 里还没写上的字段，以 `ROADMAP.md` 第 2 步为准。生成器也不会把同一份结构体登记成多个话题名，字段顺序也还没按上游的规则重排。

上一页：[uORB](02-uorb.md)  
下一页：[上游源码放在哪](04-upstream.md)

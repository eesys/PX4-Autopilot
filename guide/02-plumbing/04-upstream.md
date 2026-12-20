# 上游源码放在哪

读 `../PX4-Autopilot` 时按这张表找。学习树里新写的文件，也必须放在上游已经有的路径上。

| 路径 | 里面是什么 |
| --- | --- |
| `platforms/nuttx` | 飞控板上的实时操作系统 NuttX。板子上的 PX4 跑在它上面 |
| `platforms/posix` | 让同一套飞控在电脑上跑，对着仿真，这叫 SITL（Software In The Loop） |
| `platforms/common` | 和具体板子无关的部分。消息通道、时钟、工作队列在这里 |
| `boards/` | 某一块具体的飞控板。板子决定自己用哪一种 `platforms` |
| `msg/` | 消息的字段定义 |
| `src/modules/mc_att_control` | 多旋翼姿态环 |
| `src/modules/mc_rate_control` | 多旋翼角速度环 |
| `src/modules/control_allocator` | 混控：拧力和拉力分成各电机、各舵机的指令 |
| `src/modules/commander` | 解锁、飞行模式、出问题时的保护 |
| `src/modules/ekf2` | 用传感器估计姿态和位置。第一阶段跳过 |
| `src/modules/simulation/simulator_sih` | 简易机体 SIH |

`platforms` 这个目录名指的是「软件跑在什么系统上」，某一块电路板在 `boards/`。

上一页：[消息文件](03-messages.md)  
下一页：[每一轮怎么做](../03-workflow.md)

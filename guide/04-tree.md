# 当前这棵树

第 1 步到第 9 步已经在树上。从测试读最快。算法细节在后面几页，这里只记每个程序在检查什么。

```text
msg/**/*.msg
    九个消息的字段。人读这个，生成的头文件在 build/uORB/topics/

platforms/common/uORB/
    发布和订阅。测试在 uORB_tests/，程序名 uorb_tests

platforms/common/include/px4_platform_common/px4_work_queue/
    WorkItem 和 WorkQueue。测试在 px4_work_queue/test/，程序名 wqueue_test

src/modules/simulation/simulator_sih/
    简易机体，上游模块名叫 SIH。程序名 simulator_sih

src/modules/mc_att_control/
    姿态环。比例项的单独测试程序名 attitude_control
    闭环模块 MulticopterAttitudeControl 编进 simulator_sih

src/modules/mc_rate_control/
    角速度环模块 MulticopterRateControl，编进 simulator_sih

src/lib/rate_control/
    角速度环里的那三项计算。程序名 rate_control

src/modules/control_allocator/VehicleActuatorEffectiveness/
    Quad-X 混控。程序名 actuator_effectiveness_rotors

src/modules/commander/
    上锁和解锁。程序名 commander
```

## 每个测试在检查什么

`uorb_tests` 前半段用几种小结构体检查发布和订阅：还没人发布、发布一次、连发两次只留最新的、没有新发布时不改写调用方的变量、两个订阅者各记各的、后创建的订阅者只看到最新一份。最后一段用 [消息文件](02-plumbing/03-messages.md) 那九个消息走一遍拷贝，包括四元数四个数、解锁常量、12 个电机槽，以及 `NaN` 能原样拷过去。

`wqueue_test` 检查登记顺序和 `dt`，含义见 [固定节拍](02-plumbing/01-scheduler.md)。

`simulator_sih` 先跑开环，再跑闭环。开环：绕机头的拧力一直是 1、向上的拉力是机体 Z 的 -1 时，转速变大，`q` 离开 `(1, 0, 0, 0)`，向下的速度变成负数。闭环：飞机先向右倾斜 0.4 弧度，目标是水平。4 秒后倾斜和三轴转速都回到 0 附近。开环算法在 [四元数和简易机体](05-algorithms/01-quaternion-sih.md)，闭环在 [姿态闭环](05-algorithms/06-closed-loop.md)。

`attitude_control` 直接调用 `AttitudeControl`，检查比例项，含义见 [姿态环](05-algorithms/02-attitude.md)。水平对着水平目标时，目标转速是 0。右翼压低一个小角度、增益是 2 时，滚转目标转速约等于 `2 × sin(角度/2) × 2`。把目标四元数整体变号，输出不变。偏航权重为 0.4 时，纯偏航仍大约是「偏航角 × 传入的偏航增益」；权重为 0 时，偏航目标转速是 0。目标转速不超过 `setRateLimit`。长度为 0 的目标四元数被拒绝，上一份目标继续生效。

`rate_control` 直接调用 `RateControl`，检查角速度环，含义见 [角速度环](05-algorithms/03-rate.md)。转速和目标一样时，拧力是 0。滚转比目标慢 0.5 rad/s、比例增益是 2 时，滚转拧力是 1。积分要到下一拍才加进拧力，并且不会超过上限。角加速度让微分项把拧力减小。飞机落在地上时，积分不再累加。

`actuator_effectiveness_rotors` 检查 Quad-X 混控，含义见 [Quad-X 混控](05-algorithms/04-mixer.md)。纯滚转拧力让每条对角线上的两个电机一正一负，四个电机加起来是 0。向上的拉力让四个电机都是 0.25。

`commander` 检查上锁和解锁，含义见 [上锁和解锁](05-algorithms/05-commander.md)。刚构造出来是上锁，控制器给出非零指令时四个电机仍是 0。`arm()` 之后电机指令等于控制器的输出。`disarm()` 之后又回到 0。

## 构建和上游的差别

根目录的构建文件为了能在电脑上直接跑这些测试，比上游少了很多。例如上游把模块编成静态库，这里暂时编成可执行文件。这些差别写在文件注释和 `ROADMAP.md` 里。

第一阶段的九步都在树上。位置、估计器、摇杆、参数、板上的操作系统、传感器驱动、和 Gazebo 按同一节拍跑，以及各步记下的欠账，再按同样的方式补，直到源码和上游一致。

上一页：[每一轮怎么做](03-workflow.md)  
下一页：[四元数和简易机体](05-algorithms/01-quaternion-sih.md)

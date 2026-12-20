# 上锁和解锁

混控已经能算出四个电机各出多少力。这些数还不能直接送到桨上。人还没允许飞机转桨时，桨必须停着。管这件事的模块叫 Commander。这个词没有缩写，就是「指挥」：它回答现在允许电机转吗。姿态和拧力由前面的环去算。

它站在混控和螺旋桨之间。姿态环、角速度环、混控照常算。算出的力先经过 Commander，上锁时到不了桨上。

两个状态。刚构造出来是上锁，`arming_state` 等于 `ARMING_STATE_DISARMED`（1）。`arm()` 把它改成 `ARMING_STATE_ARMED`（2）。`disarm()` 改回去。`isArmed()` 就是这一行比较：`arming_state == ARMING_STATE_ARMED`。和上游 `Commander.hpp` 里那一行相同。

同一件事发出去两份。`vehicle_status` 里是 `arming_state`。`vehicle_control_mode.flag_armed` 是同一个事实的开关。上游注释说 `flag_armed` 是 `actuator_armed.armed` 的同义词。`actuator_armed` 是另一条消息，专门告诉输出层电机可以转了。这条消息还没进这棵树，所以这一步用 `flag_armed` 带出这个开关。

电机指令走 `publishMotors`。它收到混控的四个数。上锁时，前四个槽写成 0：控制器算出 0.25，发出去的仍是 0。解锁后，这四个槽等于传入的数。后面八个槽没有桨，写成 `NaN`。消息约定 `NaN` 表示这个槽停转。

可以把它想成汽车的钥匙。发动机控制程序可以继续算该喷多少油。钥匙在熄火位时，油不会进气缸。`arm()` 是把钥匙拧到允许运转。算法继续算，上锁时算出的力到不了桨上。

`commander` 检查四件事：构造后是上锁，`flag_armed` 是 false；控制器给出非零指令时，四个电机仍是 0；`arm()` 之后 `isArmed()` 为真，电机指令等于控制器的输出；`disarm()` 之后电机又回到 0。

闭环测试会把 `flag_armed` 设成真，这一轮没有模块去读它。机体仍直接吃拧力和拉力。

## 还没写上的

上游的 `arm()` 先做预检。预检是解锁前看一遍传感器、电池这些条件，不过就不让电机转。空中默认也不允许上锁。这一步调用 `arm()` 就解锁，调用 `disarm()` 就上锁。

上游停桨不在 Commander 里。Commander 只发布状态。混控照常把算出来的指令放进 `actuator_motors`，停着的槽写成 `NaN`。更后面的输出层看到还没解锁，就改用每个通道自己的上锁输出。那个数来自参数，不一定是 0。这一步把「上锁则写成 0」直接做在 `publishMotors` 里。

姿态环、角速度环、混控这三个开关保持 false。上游按当前飞行模式填写。没有时钟，`timestamp` 是 0。`Commander` 也还没有自己的循环。

上一页：[Quad-X 混控](04-mixer.md)  
下一页：[姿态闭环](06-closed-loop.md)

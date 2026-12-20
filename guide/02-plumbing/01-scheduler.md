# 固定节拍

上游姿态环挂在姿态消息上：`vehicle_attitude` 一发布，`SubscriptionCallbackWorkItem` 就把姿态环排进工作队列，队列线程再调用它的 `Run()`。`Run()` 自己去看时钟，算出离上次跑过了多久。

这一阶段还没有那套队列、线程和时钟。代替品是：

- 每个模块是一个 `WorkItem`，入口是 `Run(dt)`。`dt` 是这一拍的秒数，由调用者传入。
- `WorkQueue::Add` 按登记顺序记住模块。
- `WorkQueue::Run(dt)` 在当前这一个线程里，按登记顺序把每个模块调用一次，大家拿到同一个 `dt`。

测试 `wqueue_test` 检查的就是这件事：先登记的先跑，后登记的从下一拍起排在末尾。闭环里的登记顺序写在 [姿态闭环](../05-algorithms/06-closed-loop.md)。

上游的 `Run()` 没有 `dt` 参数。模块自己用高精度时钟 `hrt` 算周期。这些都还是欠账。

上一页：[电机和上锁](../01-picture/05-motors.md)  
下一页：[uORB](02-uorb.md)

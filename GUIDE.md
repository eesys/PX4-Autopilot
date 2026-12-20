# 开发指南

这份文档写给写过软件、但没做过无人机的人。先建立画面，再对着代码看。英文缩写第一次出现时会解释；后面忘了可以翻 [词表](guide/glossary.md)。

三份笔记各管一件事：

| 文件 | 作用 |
| --- | --- |
| [README.md](README.md) | 这棵树是什么，以及怎么编译、怎么跑测试 |
| [ROADMAP.md](ROADMAP.md) | 每一轮对照了上游哪些文件、写进了什么、还故意没写什么 |
| [GUIDE.md](GUIDE.md) | 背景、当前代码怎么读、下一轮怎么做。正文在 [guide/](guide/README.md) |

这三份笔记、`guide/` 和 `.cursor/` 都不是 PX4 的源码。学完、这棵树和上游完全一样时，它们要离开源码树。

这是学习代码。不要拿去飞。

## 怎么读

第一次按目录从上往下读。对着某一个测试时，先看 [当前这棵树](guide/04-tree.md)，再打开对应的算法页。

## 目录

### 1. 先建立画面

| 页 | 读完能回答 |
| --- | --- |
| [悬停的四旋翼](guide/01-picture/01-hover.md) | 飞控在做什么，第一阶段为什么先不管位置 |
| [软件里的控制链](guide/01-picture/02-control-loop.md) | 每一段计算回答什么问题，结果交给谁 |
| [坐标和转动](guide/01-picture/03-frames.md) | NED、FRD、滚转、俯仰、偏航，以及四个数怎么记姿态 |
| [转速、拧力、油门](guide/01-picture/04-quantities.md) | 这几个词在消息里各叫什么，为什么上升油门是负数 |
| [电机和上锁](guide/01-picture/05-motors.md) | Quad-X 怎么摆，什么时候允许桨转 |

### 2. 模块怎么交接、怎么按节拍跑

| 页 | 读完能回答 |
| --- | --- |
| [固定节拍](guide/02-plumbing/01-scheduler.md) | 为什么现在是单线程固定间隔，上游为什么是工作队列 |
| [uORB](guide/02-plumbing/02-uorb.md) | 发布和订阅在这棵树上怎么工作，和上游差在哪 |
| [消息文件](guide/02-plumbing/03-messages.md) | 为什么字段写在 `.msg` 里，九个消息各表示什么 |
| [上游源码放在哪](guide/02-plumbing/04-upstream.md) | 读 `../PX4-Autopilot` 时按哪张表找 |

### 3. 工作方式和当前这棵树

| 页 | 读完能回答 |
| --- | --- |
| [每一轮怎么做](guide/03-workflow.md) | 对照、最小行为、欠账、构建命令 |
| [当前这棵树](guide/04-tree.md) | 已经有哪些目录和测试，每个测试在检查什么 |

### 4. 对着代码细读

| 页 | 读完能回答 |
| --- | --- |
| [四元数和简易机体](guide/05-algorithms/01-quaternion-sih.md) | Hamilton 乘法、转动向量、三步积分 |
| [姿态环](guide/05-algorithms/02-attitude.md) | 朝向误差怎么变成目标转速，偏航权重在做什么 |
| [角速度环](guide/05-algorithms/03-rate.md) | PID 和前馈怎么变成拧力 |
| [Quad-X 混控](guide/05-algorithms/04-mixer.md) | 三轴拧力和总拉力怎么拆成四个电机 |
| [上锁和解锁](guide/05-algorithms/05-commander.md) | Commander 怎么拦住电机指令 |
| [姿态闭环](guide/05-algorithms/06-closed-loop.md) | 机体、姿态环、角速度环怎么接成一条回路 |

### 5. 词表

[guide/glossary.md](guide/glossary.md)

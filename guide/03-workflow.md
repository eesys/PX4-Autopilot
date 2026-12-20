# 每一轮怎么做

`ROADMAP.md` 开头就是工作方式，这里用直白的话说一遍。

1. 只做路线图上的下一步。先读它点名的上游文件，再写一个能用测试证明的最小行为。
2. 代码放在上游已经有的路径里。以前写过、上游并不存在的 `src/uorb.hpp` 不要再出现。
3. 一个文件里可以暂时少写。少写的部分记成欠账，写进 `ROADMAP.md`。欠账是要还的。简化版不能当成最终设计，上游的类名也要跟着用。
4. 这一轮结束就停。下一步另开一轮。
5. 用下面的命令构建并跑测试。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure
```

只有在你明确说提交时才做 git 提交。推送也一样。

类名跟着上游。消息节点叫 `DeviceNode`，调度上的模块叫 `WorkItem`。

这一轮若用到指南里还没解释过的名字、机制或物理概念，要把说明写进对应的 `guide/` 页面，并在 [词表](glossary.md) 加一行。

上一页：[上游源码放在哪](02-plumbing/04-upstream.md)  
下一页：[当前这棵树](04-tree.md)

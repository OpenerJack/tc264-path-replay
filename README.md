# TC264 Path Recording and Replay

Selected source files maintained by [OpenerJack](https://github.com/OpenerJack) for competition tasks 1 and 3 on a TC264/AURIX smart-car platform.

| Files | Purpose |
| --- | --- |
| `src/subject1_task.c`, `src/subject1_task.h` | Task state machine and integration with the original vehicle controls |
| `src/record.c`, `src/record.h` | Path recording and replay using wheel odometry and heading feedback |

This is a source excerpt, not a standalone build or flashable firmware. It expects the original project hardware abstraction, initialization, motor and remote-control modules; none of those dependencies are included. It does not include task 2, third-party drivers, data, or the original repository history.

仅发布科目一、三的指定源码。可先从 `subject1_task.c` 了解任务流程，再看 `record.c` 的轨迹录制与回放。需要原工程依赖才能编译，不可直接烧录。

License: [MIT](LICENSE).

# 关于debug

自瞄debug暂采用rerun库进行

## Markdown 状态面板

启用工具包后，使用 `LogMarkdown(path, text, stamp)` 发送完整的 Markdown 文本。
支持标题、列表和表格；省略 `stamp` 时使用当前 `steady_clock` 时间。

```cpp
#include "ne_vision/debug/ne_rerun_toolkit.hpp"

// 初始化时调用一次，也可使用已有的 Enable 配置。
NV_RERUN_REC.Enable();

// 每次状态更新时使用相同路径，发送该时刻的完整状态。
const auto stamp = std::chrono::steady_clock::now();
NV_RERUN_REC.LogMarkdown("status/summary", R"md(
## 运行状态

| 项目 | 当前值 |
| --- | --- |
| 频率 | 120 Hz |
| 跟踪状态 | Tracking |
)md", stamp);
```

在 Rerun 中将 `status/summary` 放入 **Text Document** 视图，选择工具包的
`<name>_clock` 时间线（默认 `ne_vision_clock`）。每次更新复用同一路径，
视图显示时间光标所在时刻或之前最近一次发送的状态；拖动时间线可查看历史状态。
需要与图像或标量同步时，传入相同的 `stamp`。未启用工具包时调用会直接返回。

实现使用带时间戳的 `rerun::TextDocument`，媒体类型设为 Markdown，参见
[Rerun TextDocument 文档](https://rerun.io/docs/reference/types/archetypes/text_document)。

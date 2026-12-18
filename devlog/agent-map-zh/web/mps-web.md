# mps-web — 文档站

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-web.md](../../agent-map/web/mps-web.md) · **相邻** [mps-test](../test/mps-test.md)、[xtask](../tooling/xtask.md)

**负责** 已发布的文档站：Dioxus 0.7 fullstack SSR，中英双语，31 个页面模块，7.1k 行。它只读 `mps-formula` 和生成的指标，不含物理。

**入口** [lib.rs](../../../crates/mps-web/src/lib.rs)。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 一个模块一页 | [pages/](../../../crates/mps-web/src/pages) |
| 布局、导航、样式 | [layouts/mod.rs](../../../crates/mps-web/src/layouts/mod.rs) |
| 翻译 | `src/i18n/locales/`（[en.ftl](../../../crates/mps-web/src/i18n/locales/en.ftl)、`zh-CN.ftl`） |
| 站点显示的每个数字 | [metrics.rs](../../../crates/mps-web/src/metrics.rs) —— **生成物** |

## 不能破坏

- **两种语言、同一个键**。新键要同时进两个 `.ftl`；`web-audit` 会查键对齐、未使用键、占位符绑定。
- 页内锚点和导航 id 也在检查范围内：改标题会打断审计。
- 站点上的数字全部来自 `metrics.rs`，永远不要在页面里手写数字。

## 怎么验证

`cargo run -p xtask -- web-audit`（9 项检查，进程内运行）与 `crates/mps-test/src/web/`。

## 怎么改

1. 在 `pages/` 下加或改页面模块，接进 `pages/mod.rs` 与导航。
2. 两个语言文件都补上。
3. 页面要显示计数时从 `metrics.rs` 读（先 `dump-metrics`）。
4. 跑 `cargo run -p xtask -- web-audit`，再跑门禁。

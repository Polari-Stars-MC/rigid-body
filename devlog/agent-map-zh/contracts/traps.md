# 陷阱——看起来像 bug、其实是设计决定

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [traps.md](../../agent-map/contracts/traps.md) · 每个 crate 页还会列它自己的陷阱；这里是跨仓库那些。

1. **禁止 `cargo fmt --all`**。它会把 vendored 的 `rapier/` 按上游基线重排。只格式化工作区成员。
2. **`panic = "abort"` 会打穿所有 FFI 边界**（[cross-crate](cross-crate.md)）。
3. **源 crate 里的 `#[cfg(test)]` 是守卫失败**——包括"顺手加一条断言"。测试只住在 [mps-test](../test/mps-test.md)。
4. **改了源模块名却不改镜像**会两头出错：`mod` 悬空，或覆盖静默丢失被 `verify_module_mirror` 抓到。
5. **README 的散文会过期**（成员数、步骤表），但它的规模表是生成的。要信就信 [Cargo.toml](../../../Cargo.toml) 和 [verify.rs](../../../crates/xtask/src/verify.rs)。
6. **代码注释里仍会出现已退休的 `docs/**` 页面名**。那是历史，不是指令；`devlog/` 才是现役文档根。
7. **用 `grep 'extern "system" fn'` 估 JNI 面会差两个数量级**——7 行 vs 940 个入口（[mps-jni](../host/mps-jni.md)）。
8. **头文件里的类型是"选择加入"的**。新类型不进 `[export] include` 就永远到不了 C 宿主，而且没有任何门禁步骤会提醒你（[mps-core](../core/mps-core.md)）。
9. **根帧数字不是物理**。`translation`、位姿镜像、`recenter` 是给宿主和仲裁区读的；拿它们算力，等于把 1e26 m 的 ulp 问题原样请回来（[mps-cosmos](../cosmos/mps-cosmos.md)）。
10. **很多"缺失功能"是决定**。旋转框架只嵌一层、cosmos 没有碰撞体 API、跨帧接触是惰性的、潮汐只做自旋。动手"修"之前先读 [cosmos-frame-capabilities.md](../../cosmos-frame-capabilities.md) 和 [POA.md](../../POA.md)。
11. **一个仲裁区、两个描述符符号**。`mps_arena_mode_descriptor_v1` 与 `mps_unsafe_mode_descriptor_v1` 分开，正是为了两个库能同时链进一个宿主（[mps-mode-abi](../arena/mps-mode-abi.md)）。
12. **`ARENA_VERSION` 在两个头文件里冲突**——`cosmos.h` 里叫 `COSMOS_ARENA_VERSION`（[mps-arena](../arena/mps-arena.md)）。
13. **仲裁区布局版本不是命令协议版本**：core v7、cosmos v5，而命令协议两边都是 3。
14. **文件名与目录名也是规则的一部分**。`devlog/` 下每页必须能从 [main.md](../../main.md) 到达；新 crate 页必须从 [agent-map-zh.md](../../agent-map-zh.md)（英文侧是 [agent-map.md](../../agent-map.md)）加链接。

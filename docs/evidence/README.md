# 证据

每条记录一件**已经被仓库钉住**的事：哪段代码、哪条命令、失败时会怎样。不记录「应该再测什么」。

数字会过期。计数以 `crates/mps-web/src/metrics.rs` 为准，那份文件由 xtask 生成；本目录不复制那些数字。

| 记录 | 钉住了什么 |
| --- | --- |
| [error-codes.md](error-codes.md) | 七个 `ERR_*` 双侧相等 |
| [module-mirror.md](module-mirror.md) | 测试目录与源模块一致 |
| [metrics.md](metrics.md) | 文档站计数与源码一致 |
| [abi-versions.md](abi-versions.md) | arena ABI 与 FFM 版本一起动 |
| [world-step.md](world-step.md) | 步进性能矩阵的命令和 CSV |
| [numeric-domains.md](numeric-domains.md) | 已迁移的 checked 公式 |
| [numeric-drift.md](numeric-drift.md) | f64 长时积分漂移、挖洞唤醒、长期轨道、Plummer 软化、双世界一致性、录制重演位级守门 |
| [convergence.md](convergence.md) | 自适应子步收敛性、天体自转、central_body 切换 SOI 契约 |
| [performance-domains-fracture.md](performance-domains-fracture.md) | 冻结域步进开销（B1）与接触力→自动碎裂闭环（B2） |
| [real-physics-validation.md](real-physics-validation.md) | 与解析解对照的真实物理系列：终端速度、摩擦/恢复系数能量学、Hohmann 闭环、颗粒休止角 |
| [engine-compare.md](engine-compare.md) | 与 Jolt 的同负载性能对比协议（含对齐要求） |
| [hyperreal-feasibility.md](hyperreal-feasibility.md) | hyperreal 0.13 实测：232 B `Real`、2000× 算子成本、精确表示随步数增长、`Real` 非 `Sync` 的编译证据 |
| [exact-arithmetic-alternatives.md](exact-arithmetic-alternatives.md) | 精确算术候选横评：许可证矩阵、`Send+Sync` 实测、`num-rational`/自建 `Surd` 都比 hyperreal 慢、符号化开方能让 `\|v\|²` 精确落在有理数域 |
| [composition-strategy.md](composition-strategy.md) | 库组合实测：过滤器基本免费、`i128` 0.95×、`robust` 1.57×、双表示同步 693×、分片绕 `!Sync` 无效；权威数字以 `crates/mps-test/src/precision_ladder.rs` 为准 |
| [lazy-shared-values.md](lazy-shared-values.md) | 惰性共享实测：`OnceLock<Real>`/`RwLock<Real>` 编译不过、`Mutex<Real>` 8 线程慢 35 倍、发布后读取 0.6 ns（对重算 6900×）、八线程抢同一槽只算一次 |
| [lossless-precision-methods.md](lossless-precision-methods.md) | 无损精度四阶段实测：Kahan 把累加误差压到 0（1.5×）、DD 救不了存储期丢位（误差仍 1.0）、浮动原点零成本、`mps-core` 缺 recenter |
| [f128-feasibility.md](f128-feasibility.md) | rapier 兼容 f128 实测：stable 上 `E0658`、`num-traits`/`simba`/`glamx` 均无 f128、SIMD 无 f128 lane、binary128 软浮点 36–68×（DD 只 5.7–14.8×） |

CI 本身（fmt、clippy、`cargo test`、release 构建、Linux 上的 `rigid_body.h` 与 `cosmos.h` diff、`web_audit.py`）记在 `.github/workflows/ci.yml`，不在这里重复步骤。

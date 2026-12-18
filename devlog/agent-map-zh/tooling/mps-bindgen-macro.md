# mps-bindgen-macro — Java 标记宏

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-bindgen-macro.md](../../agent-map/tooling/mps-bindgen-macro.md) · **相邻** [xtask](xtask.md)、[mps-jni](../host/mps-jni.md)

**负责** 三个惰性属性宏 `#[java_struct]`、`#[java_enum]`、`#[java_field]`。它们不生成任何运行时代码；`xtask gen-java` 扫描**源码文本**找到它们并生成 Java 值类。0.3k 行，`publish = false`。

**入口** [lib.rs](../../../crates/mps-bindgen-macro/src/lib.rs)。

## 不能破坏

- **"保持惰性"就是契约**。宏不得改变类型布局、不得派生任何东西、不得发出代码——同一份源码既要被编进 `cdylib`，又要被文本扫描器读。
- 标记必须保持纯 ASCII，否则 `gen-java` 的扫描会失效。

## 怎么验证

`cargo run -p xtask -- gen-java`，然后 `xtask verify` 的 `javagen` 步骤（它会用 `javac` 真的编译一遍）——见 [gate](../contracts/gate.md)。

## 怎么改

1. 新注解 → 同一次改动里教给 [gen_java.rs](../../../crates/xtask/src/gen_java.rs) 和 JNI 声明生成器。
2. 宏展开保持为空。

# stm32h743iit6-embedfire-motor-control

STM32H743IIT6（野火/EmbedFire 电机控制板）+ embassy 的 FOC 电机控制示例，使用本仓库的 `spinphony` 库（本地 path 依赖）。

## 依赖

- stable 工具链（`rust-toolchain.toml` 已指定 `rust-src` 和 `thumbv7em-none-eabihf`）
- `probe-rs`（`.cargo/config.toml` 里 runner 为 `probe-rs run --chip STM32H743IITx`）：`cargo install probe-rs-tools`

## 构建 / 烧录

该示例是独立 crate（拥有自己的 `Cargo.toml`、`.cargo/config.toml`、`rust-toolchain.toml`），不会被根仓库的 `cargo check --all-targets` 当作 host example。

```sh
cd examples/stm32h743iit6-embedfire-motor-control
cargo build --release
cargo run --release      # 需要连接 probe-rs 支持的调试器
```

## 说明

- `src/main.rs` 里单电机 FOC 控制任务等默认被注释，按硬件接线需要取消注释对应 `_spawner.spawn(...)`。
- 已移除 EtherCAT / CANopen(zencan) / FDCAN 相关代码和依赖。
- `common-no-std` 里的 `mk_static!` 宏已经迁到 `src/util/macros.rs`。

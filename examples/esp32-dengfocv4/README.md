# esp32-dengfocv4

ESP32 + embassy 的 dengFOC v4 电机控制示例，使用本仓库的 `spinphony` 库（本地 path 依赖）。

## 依赖

- 安装 esp 工具链：`cargo install espup` 后执行 `espup install`
- 安装烧录工具：`cargo install espflash`
- `rust-toolchain.toml` 已指定工具链 channel 为 `esp`

## 构建 / 烧录

该示例是独立 crate（拥有自己的 `Cargo.toml`、`.cargo/config.toml` 和 `rust-toolchain.toml`），不会被根仓库的 `cargo check --all-targets` 当作 host example。

```sh
cd examples/esp32-dengfocv4
cargo build --release
cargo run --release      # .cargo/config.toml 里配置了 espflash runner
```

`.cargo/config.toml` 还提供 `cargo flash_and_monitor` alias。

## 说明

- 音乐模块通过 `#[path = "../../motor_singing/music/mod.rs"] mod music;` 复用根仓库 `examples/motor_singing/music` 里的实现。
- 接线信息请看 `src/main.rs` 中的 GPIO 配置和 `diagram.json` / `wokwi.toml`。
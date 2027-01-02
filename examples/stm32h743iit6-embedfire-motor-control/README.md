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

## 硬件（野火 STM32H743 电机控制板 · 新驱动板）

| 项 | 说明 |
|---|---|
| 电流采样 | 三相 **inline** 分流电阻（串在相线里）+ AMC1200 隔离运放（增益 8）+ 10 kΩ 差分转单端。新驱动板 `0.01 Ω / 2 W`、偏置 `1.65 V`（旧板 `0.02 Ω / 1.24 V`），见[官方文档](https://doc.embedfire.com/motor/motor_tutorial/zh/latest/basis_part/brushless_temp_vbus_triphase_current.html)。换算 `i = (V_adc − V_bias) / (8 × 0.01)`，量程 ±20.6 A；`RSENSE` / `GAIN` 写在 `triple_shunt_current_sensor_amc1200sdubr.rs`，偏置上电标定、不写死；本板极性与“流入相线为正”相反，`adc_to_current` 里取了负号 |
| ADC | H743 16 位（`AdcConfig.resolution = None` 保持复位默认），ADC 时钟 50 MHz |
| PWM | TIM1 互补 PWM 20 kHz，死区 100 tick（0.42 µs @ 240 MHz），母线 24 V → 死区 / 管压降误差 ≈ 0.20 V（`task/motor_bringup.rs` 的 `DEAD_TIME_VOLTAGE`） |
| 编码器 | 4000 CPR ABI 编码器（1000 线 × 4），Z 相自动复位已关闭（标定甩磁链时会跨过 Z 相） |
| 电机 | 42JSF840AS10008，4 极对，Rs ≈ 0.59 Ω，Ls ≈ 0.66 mH，ψ ≈ 0.0048 Wb，J ≈ 2e-6 kg·m² |
| 控制环 | 10 kHz（`Ticker::every(100us)`），电流 : 速度 : 位置 = 1 : 10 : 100 |

## 采样与标定要点

- **同步采样**：`TripleShuntCurrentSensorAmc1200sdubr::enable_synchronized_sampling()` 直接写 PAC 配 ADC 注入组（`JSQR.JEXTSEL = 8` 即 `TIM1_TRGO2`、`JEXTEN = 上升沿`，三个 rank 采 iu / iv / iw，`CR.JADSTART = 1`），`main.rs` 里 `complementary_pwm.set_mms2(Mms2::UPDATE)` 让 update 事件出现在计数波峰 / 波谷（20 kHz 下每 25 µs 一次），`read()` 读 `JDR1..3`。embassy-stm32 0.6.0 的触发 / 注入组 API 只对 `adc_v2 / v3 / g4` 开，H7（`adc_v4`）只能这么写；等不到第一次触发会退回软件触发。
- **标定**（`MotorCalibrator`）：电流零偏 → 相序 → 编码器零位 → Rs → Ls → 磁链。标定期间关掉电流低通（`set_filter_enabled(false)`，`LsEstimator` 要干净的电流），`MotorCalibratorParam::dead_time_voltage = DEAD_TIME_VOLTAGE`；`LsEstimator` 是积分形式 `L·Δi = ∫u dt − Rs·∫i dt`（默认 `ls_samples = 20`，2 ms 窗口）。
- **无感任务**（`task/sensorless_control_task.rs`）循环跑三个阶段：`ph1` V/F 开环、`ph2` V/F 启动的无感（启动 → 强拖 → 交接 → 观测器闭环）、`ph3` IPD 启动的无感。遥测行 `ph t vr iqr ve vo id iq ud uq te ld`：`te` 观测器电角度误差、`ld` 负载角、`ve` / `vo` 编码器速度 / 观测器速度。观测器用扣掉死区电压后的 αβ 电压；`SensorlessSwitchParam::handover_id_ramp_time = 0.1 s`。

## 实测（当前代码）

- 标定：`rs ≈ 0.69~0.73 Ω`（名义 0.59，偏高 15~20%，待查）、`ls ≈ 0.62~0.78 mH`（名义 0.66）、`flux ≈ 0.0048 Wb`、`phase_order = Normal`
- 有感：速度 / 位置环稳态跟踪良好；位置 30° 步进静差 0.3°（同步采样前 2°）
- 无感：V/F 与 IPD 两种启动都能交接并稳定闭环到 30 rad/s，110~115 s 运行 0 次保护中止；观测器电角度误差开环段 ≈ 0.09 rad、交接 / 闭环段 ≈ 0.11 rad
- 已知问题：Rs 标定偏高（零偏每次在 −0.24~−0.52 A 对应值之间变化，怀疑零漂或管压降非线性）；观测器 / 速度环带宽受 PLL 与速度环相位滞后限制（PLL 20 Hz + SMO 2 ms 会振荡，已回退到 12 Hz / 4 ms）

## 电流采样说明

这块板的分流电阻串在相线里（inline），不是低侧或母线单电阻，隔离运放任何时候都能测到相电流，所以**不需要**单 / 双电阻电流重构；如果换板或只采两相，见根仓库 README TODO 里的电流重构条目。

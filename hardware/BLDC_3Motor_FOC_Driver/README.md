# PipeRobot BLDC 3-Motor FOC Driver Board

基于 `STM32F407ZGT6` + 3× `DRV8316CTRGFR` 的三路无刷直流电机 FOC 一体化驱动控制板（融合原 STM32F407 最小系统板与 3 块 SimpleFOC mini V2 驱动板）。

## 1. 硬件规格摘要

- **集成方式**：芯片级一体化主板（4 层矩形 PCB，约 90×65 mm，四角 M3 安装孔）
- **主控芯片**：`STM32F407ZGT6`（LQFP144，8 MHz 外部晶振，168 MHz 主频，SWD 调试 + 复位按键 + BOOT0 跳线 + 状态 LED）
- **电机驱动**：3× `DRV8316CTRGFR`（WQFN-40，3x PWM 模式，固定 0.3 V/A 增益，`330 Ω + 22 pF` 电流采样 RC 滤波，`nFAULT` 上拉，`nSLEEP` 下拉，本地 `470 µF / 35 V` + 陶瓷去耦）
- **供电与保护**：
  - 18 V 母线输入（`XT30`）→ `10 A` 保险丝 → P-MOS 防反接 → `TVS`（SMBJ24A）→ `VM_18V`
  - `18 V → 5 V` Buck（`TPS54360B`，4.5–60 V 3.5 A + `B360A` 60 V 续流）→ `3.3 V` 低噪 LDO（`AMS1117-3.3`）→ 数字 `+3V3`（磁珠隔离模拟 `VDDA/VREF+` `+3V3_A`）
  - 3 路 Hall 供电统一走外部 `+3V3`，每路信号加 `4.7 kΩ` 上拉至 `+3V3`；3 颗 `DRV8316C` 的 `VREF/ILIM` 接 `+3V3_A` 与 ADC 共参考，电流采样滤波为 `330 Ω + 1 nF`
- **通信与采样**：
  - `USART6`（`PG14 (TX) / PG9 (RX)`）→ `PH2.0-4P`（对接树莓派/主控，不对外输出 3.3 V）
  - `CAN1`（`PD0 (RX) / PD1 (TX)`）→ 3.3V CAN 收发器 + 120 Ω 终端电阻跳线 → `PH2.0-4P`（不对外输出 3.3 V）
  - 母线电压采样：`PA3 (ADC1_IN3)` 分压 + RC 滤波
- **接插件**：`XT30`（18 V 输入）、3× `XH2.54-3P`（U/V/W）、3× `PH2.0-5P`（Hall）、2× `PH2.0-4P`（UART / CAN）、`2.54 mm 4P`（SWD）
- **装配工艺**：嘉立创 SMT 单面贴片为主 + 插件手焊；阻容以 `0603` 为主，优先立创商城基础库/现货器件

## 2. 引脚分配（对齐 `firmware/docs/cubemx_setup.md`）

| 模块 | 资源 | 引脚分配 | 控制 / 检测脚 |
|---|---|---|---|
| 电机 A | TIM1 / TIM3 / ADC1 | PWM: `PA8 / PA9 / PA10`<br>Hall: `PA6 / PA7 / PB0`<br>SOx: `PC0 / PC1 / PC2` | `nSLEEP_A: PE0`<br>`nFAULT_A: PE3` |
| 电机 B | TIM8 / TIM4 / ADC2 | PWM: `PC6 / PC7 / PC8`<br>Hall: `PB6 / PB7 / PB8`<br>SOx: `PC3 / PC4 / PC5` | `nSLEEP_B: PE1`<br>`nFAULT_B: PE4` |
| 电机 C | TIM2 / TIM5 / ADC3 | PWM: `PA5 / PB3 / PB10`<br>Hall: `PA0 / PA1 / PA2`<br>SOx: `PF3 / PF4 / PF5` | `nSLEEP_C: PE2`<br>`nFAULT_C: PE5` |
| 通信与采样 | USART6 / CAN1 / ADC1 | UART: `PG14 (TX) / PG9 (RX)`<br>CAN: `PD0 (RX) / PD1 (TX)` | `VBUS_ADC: PA3 (IN3)` |
| 调试与指示 | SWD / GPIO | `PA13 (SWDIO) / PA14 (SWCLK)` | `LED0: PD12` / `LED1: PD13` |

## 3. 工作目录说明

- `work/`：临时快照、器件选型核验记录、原理图/PCB 导出文件与检查报告。

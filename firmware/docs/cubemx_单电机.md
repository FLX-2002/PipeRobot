# CubeMX 单电机配置步骤（F407ZGT6）

目标：先只跑通电机 A。生成工程后代码由我补。

---

## 1. 新建工程

`File → New Project` → 搜索框输入 `STM32F407ZGT6` → 双击 **LQFP144** 那一行 → `Start Project`

## 2. 时钟源

| 位置 | 设置 |
|---|---|
| System Core → RCC → HSE | **Crystal/Ceramic Resonator** |
| System Core → SYS → Debug | **Serial Wire** |

## 3. Clock Configuration

在时钟树页面顶部输入或点选：

```
Input frequency (HSE) : 8
PLL Source Mux        : HSE
/ M                   : 8
* N                   : 336
/ P                   : 2
/ Q                   : 7
System Clock Mux      : PLLCLK
AHB Prescaler         : /1
APB1 Prescaler        : /4
APB2 Prescaler        : /2
```

页面下方必须显示：`HCLK = 168 MHz`、`APB1 Timer clocks = 84 MHz`、`APB2 Timer clocks = 168 MHz`

## 4. TIM1 —— 三相 PWM

`Timers → TIM1`

**Channel 设置**
- Channel1 → `PWM Generation CH1`
- Channel2 → `PWM Generation CH2`
- Channel3 → `PWM Generation CH3`
- Channel4 → `PWM Generation CH4`

右侧芯片图上会自动出现 **PA8 / PA9 / PA10 / PA11**。

**Parameter Settings**

| 参数 | 值 |
|---|---|
| Prescaler | `0` |
| Counter Mode | **Center Aligned Mode 1** |
| Counter Period (ARR) | `2099` |
| Internal Clock Division | No division |
| Repetition Counter | `0` |
| auto-reload preload | **Enable** |

**CH1 / CH2 / CH3**（三个都一样）

| 参数 | 值 |
|---|---|
| Mode | PWM mode 1 |
| Pulse | `0` |
| Output compare preload | **Enable** |
| Fast Mode | Disable |
| CH Polarity | High |

**CH4**

| 参数 | 值 |
|---|---|
| Mode | **PWM mode 2** |
| Pulse | `2079` |
| Output compare preload | **Enable** |
| CH Polarity | High |

**Dead Time** = `0`，**Break** 不用管

## 5. TIM3 —— Hall 捕获

`Timers → TIM3` → **Combined Channels = `Hall Sensor`**

自动占用 **PA6 / PA7 / PB0**。

| 参数 | 值 |
|---|---|
| Prescaler | **`839`**（84 MHz → 100 kHz，1 计数 = 10 µs，最低测约 15 rpm） |
| Counter Period | `65535` |
| IC1 Filter | `8` |
| IC1 Prescaler | No division |
| IC1 Polarity | Rising Edge |

## 6. TIM6 —— 10 kHz 控制节拍

`Timers → TIM6`

| 参数 | 值 |
|---|---|
| Activated | 勾上 |
| Prescaler | **`0`** |
| Counter Period | **`8399`**（84 MHz ÷ 8400 = 10 kHz；不能填 0，ARR=0 计数器会停） |
| auto-reload preload | Enable |

`NVIC Settings` 页 → 勾选 **`TIM6_DAC_IRQn`**

## 7. ADC1 —— 三相电流

`Analog → ADC1`

**勾选引脚**：`IN10`(PC0)、`IN11`(PC1)、`IN12`(PC2)

**Parameter Settings → ADC_Settings**

| 参数 | 值 |
|---|---|
| Clock Prescaler | PCLK2 divided by 4 |
| Resolution | 12 bits |
| Scan Conversion Mode | Enable |
| Continuous Conversion Mode | Disable |
| Discontinuous Conversion Mode | Disable |

**Parameter Settings → ADC_Injected_ConversionMode**

| 参数 | 值 |
|---|---|
| Injected Conversion Mode | **Enable** |
| Number Of Conversion | `3` |
| External Trigger Source | **Timer 1 Capture Compare 4 event** |
| External Trigger Edge | **Rising edge** |
| Auto Injected Conversion | Disable |

**Parameter Settings → ADC_Injected_Channel_Config1/2/3**

| Rank | Channel | Sampling Time | Injected Offset |
|---|---|---|---|
| 1 | Channel 10 | 15 Cycles | 0 |
| 2 | Channel 11 | 15 Cycles | 0 |
| 3 | Channel 12 | 15 Cycles | 0 |

## 8. GPIO

`System Core → GPIO`

| 引脚 | 配置 | 标签 | 初始电平 |
|---|---|---|---|
| **PE0** | GPIO_Output | `NSLEEP` | **Low** |
| **PE3** | GPIO_Input + Pull-up | `NFAULT` | — |
| **PD12** | GPIO_Output（可选，状态灯） | `LED0` | Low |

## 9. USART6 —— 调试串口

`Connectivity → USART6` → Mode = **Asynchronous**
- Baud Rate `115200`，8N1（其余默认）
- 自动占用 **PG9 (TX) / PG14 (RX)**
- `NVIC Settings` → 勾选 **USART6 global interrupt**

## 10. NVIC 优先级

`System Core → NVIC`

| 中断 | Preemption Priority |
|---|---|
| TIM6_DAC_IRQn | `1` |
| USART6 | `4` |

## 11. Project Manager

`Project Manager` 页

| 项 | 值 |
|---|---|
| Project Name | `PipeRobot` |
| Project Location | `D:\Robot Cortorl\firmware` |
| Application Structure | Advanced |
| Toolchain / IDE | **Makefile** |

`Code Generator` 页
- ☑ Copy only the necessary library files
- ☑ **Generate peripheral initialization as a pair of '.c/.h' files per peripheral**
- ☑ Keep User Code when re-generating

点 **GENERATE CODE**。

---

## 接线

```
驱动器 SimpleFOC mini V2
  PWM_U  → PA8      Hall1 → PA6
  PWM_V  → PA9      Hall2 → PA7
  PWM_W  → PA10     Hall3 → PB0
  SOA    → PC0      nSLEEP → PE0
  SOB    → PC1      nFAULT → PE3
  SOC    → PC2
  VM     → 电源 +18V      GND → 电源 GND + 开发板 GND（必须共地）
  VREF/3.3V → 开发板 3.3V（给 SOx 做参考，接驱动板的 3.3V 输出即可）
```

> Hall 线如果是开漏输出，PA6/PA7/PB0 内部上拉不够，外面加 4.7 kΩ 到 3.3 V。

---

## 生成之后

工程会出现在 `D:\Robot Cortorl\firmware\PipeRobot\`。

告诉我，我把电机控制代码补进去。
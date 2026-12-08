# STM32CubeMX 配置（最终版 · F407ZGT6）

**芯片**：STM32F407ZGT6 / LQFP144，8 MHz 晶振，168 MHz
**工具链**：CubeMX 生成 **Makefile** 工程 → VSCode + EIDE 导入
**被控对象**：3 台 Hall 无刷电机（FOC）+ 1 台丝杠步进 + 与主控/树莓派通信

---

## 方案定死的几件事

| 项 | 决定 | 理由 |
|---|---|---|
| 主控芯片 | **STM32F407ZGT6** | FPU + 168 MHz，三电机 + 步进够用，引脚不打架 |
| 控制环 | **10 kHz**（TIM6） | 电机电气时间常数 61 µs，10 kHz 足够 |
| PWM | **40 kHz 中心对齐** | 171 µH 电感，25 kHz 纹波就 1.3 A，必须往高走 |
| 电流采样 | **PWM 峰值硬件触发注入组** | 峰值时三相下管全开，才能采到低边电流 |
| sin/cos | **查表**，不调 `sinf()` | 数学库一次几百周期，三电机直接爆 |
| ISR | **直接读寄存器**，不调 HAL | HAL 的参数检查在 10 kHz 下就是浪费 |
| 丝杠 | **STEP/DIR**，TIM12 发脉冲 | 不占算力，加减速靠改 ARR |

**CPU 预算**（按上面写法）：FOC 3×(10 kHz×1200 周期) = 36 M 周期 ≈ **21%**，
加 Hall、步进、通信、保护 ≈ **40%**。留 60% 余量。

---

## 引脚分配表（F407ZGT6 最终版）

### 功率 PWM —— 3 组，CH1/2/3 → U/V/W

| | 定时器 | U | V | W | CH4（内部触发，不接线） | ARR |
|---|---|---|---|---|---|---|
| 电机 A | TIM1 | PA8 | PA9 | PA10 | PA11 | 2099 |
| 电机 B | TIM8 | PC6 | PC7 | PC8 | PC9 | 2099 |
| 电机 C | TIM2 | PA5 | PB3 | PB10 | PB11 | 1049 |

> CH4 不接任何东西，只用来产生 ADC 触发脉冲。CubeMX 会自动占掉 PA11/PC9/PB11，无所谓，本来也没别的用途。

### Hall —— 3 组

| | 定时器 | H1 | H2 | H3 |
|---|---|---|---|---|
| 电机 A | TIM3 | PA6 | PA7 | PB0 |
| 电机 B | TIM4 | PB6 | PB7 | PB8 |
| 电机 C | TIM5 | PA0 | PA1 | PA2 |

### 电流采样 —— 3 组 ADC

| | ADC | U | V | W | 触发源 |
|---|---|---|---|---|---|
| 电机 A | ADC1 | PC0 (IN10) | PC1 (IN11) | PC2 (IN12) | TIM1_CC4 |
| 电机 B | ADC2 | PC3 (IN13) | PC4 (IN14) | PC5 (IN15) | TIM8_TRGO |
| 电机 C | ADC3 | PF3 (IN9) | PF4 (IN14) | PF5 (IN15) | TIM2_TRGO |

### 丝杠步进

| 信号 | 引脚 | 说明 |
|---|---|---|
| STEP | **PB14** | TIM12_CH1 输出脉冲 |
| DIR | **PB15** | GPIO 输出 |
| EN | **PD7** | GPIO 输出（低有效，部分驱动器没有这个脚） |

### 驱动器控制

| 信号 | 引脚 | 配置 |
|---|---|---|
| nSLEEP_A / B / C | **PE0 / PE1 / PE2** | GPIO 输出，上电低（休眠，安全） |
| nFAULT_A / B / C | **PE3 / PE4 / PE5** | GPIO 输入 + 上拉 + EXTI 下降沿 |

### 限位开关

| 信号 | 引脚 |
|---|---|
| LIMIT_1 ~ LIMIT_4 | **PE6 / PE7 / PE8 / PE9**，输入上拉 |

### 通信

| 用途 | 引脚 | 配置 |
|---|---|---|
| 与主控/树莓派 | **PG9 (RX) / PG14 (TX)** | USART6，115200，开中断 |
| 小节间总线（可选） | **PD0 (RX) / PD1 (TX)** | CAN1，1 Mbps |

### 其他

| 信号 | 引脚 |
|---|---|
| 调试 SWD | PA13 / PA14 |
| 状态灯 | PD12 / PD13（可选） |

### 定时器占用总表

| 定时器 | 用途 |
|---|---|
| TIM1 / TIM8 / TIM2 | 电机 A / B / C PWM |
| TIM3 / TIM4 / TIM5 | Hall A / B / C 捕获 |
| TIM6 | 10 kHz 控制节拍 |
| TIM7 | 1 MHz 时间戳（Hall 插值） |
| TIM12 | 丝杠 STEP 脉冲 |
| TIM9/10/11/13/14 | **空闲**，以后加第 4 台电机还能用 |

---

## 一、System Core

### RCC
`System Core → RCC` → **HSE = Crystal/Ceramic Resonator**，LSE = Disable

### SYS
`System Core → SYS` → **Debug = Serial Wire**（不要 JTAG，会占 PB3），Timebase = SysTick

### Clock Configuration

```
HSE             : 8 MHz
PLL Source Mux  : HSE
/ M             : 8
* N             : 336
/ P             : 2
/ Q             : 7
System Clock    : PLLCLK
AHB /1  → 168 MHz
APB1 /4 → 42 MHz（定时器 84 MHz）
APB2 /2 → 84 MHz（定时器 168 MHz）
```

图上必须看到 `HCLK = 168`、`APB1 Timer clocks = 84`、`APB2 Timer clocks = 168`。

---

## 二、PWM 定时器（TIM1 / TIM8 / TIM2）

三个定时器配置**完全一样**，只有 ARR 不同。

`Timers → TIMx`：Channel1/2/3 → `PWM Generation CH1/2/3`，Channel4 → `PWM Generation CH4`

**Parameter Settings**

| 参数 | 值 |
|---|---|
| Clock Source | Internal Clock |
| Prescaler (PSC) | `0` |
| Counter Mode | **Center Aligned Mode 1** |
| Counter Period (ARR) | TIM1/TIM8 = `2099`，TIM2 = `1049` |
| Internal Clock Division | No division |
| Repetition Counter | `0` |
| auto-reload preload | Enable |

**CH1 / CH2 / CH3**

| 参数 | 值 |
|---|---|
| Mode | PWM mode 1 |
| Pulse | `0` |
| Output compare preload | Enable |
| Fast Mode | Disable |
| CH Polarity | High |

**CH4**

| 参数 | 值 |
|---|---|
| Mode | **PWM mode 2** |
| Pulse | TIM1/TIM8 = `2079`，TIM2 = `1029` |
| Output compare preload | Enable |
| CH Polarity | High |

**Dead Time** = `0`（DRV8316C 内部有死区），**Break** = Disable

---

## 三、Hall 定时器（TIM3 / TIM4 / TIM5）

`Timers → TIMx` → **Combined Channels = Hall Sensor**

| 参数 | 值 |
|---|---|
| Prescaler | **`839`**（84 MHz → 100 kHz，1 计数 = 10 µs，最低测约 15 rpm） |
| Counter Period | `65535` |
| IC1 Filter | `8` |
| IC1 Prescaler | No division |
| IC1 Polarity | Rising Edge |

Hall Sensor 模式已自动把 CH1/2/3 做 XOR、从模式设成 Reset。

---

## 四、基准定时器

### TIM6 —— 10 kHz 控制节拍
Activated，**Prescaler `0`**，**Counter Period `8399`**（84 MHz ÷ 8400 = 10 kHz），auto-reload preload Enable
`NVIC → TIM6_DAC_IRQn = Enable`

### TIM7 —— 1 MHz 时间戳
Activated，**Prescaler `83`**，**Counter Period `65535`**，不开中断

---

## 五、ADC（ADC1 / ADC2 / ADC3）

每个 ADC 三个通道，注入组，由 PWM 定时器触发。

**Parameter Settings（三个 ADC 一样）**

| 参数 | 值 |
|---|---|
| Clock Prescaler | PCLK2 divided by 4 |
| Resolution | 12 bits |
| Scan Conversion Mode | Enable |
| Continuous Conversion Mode | Disable |
| Discontinuous Conversion Mode | Disable |
| **Injected Conversion Mode** | **Enable** |
| Number Of Conversion（Injected） | `3` |
| **External Trigger Edge（Injected）** | **Rising edge** |
| Auto Injected Conversion | Disable |
| Injected Context Queue | Disable |

**各 ADC 的通道和触发源**

| ADC | Rank1 | Rank2 | Rank3 | 触发源（Injected） |
|---|---|---|---|---|
| ADC1 | IN10 (PC0) | IN11 (PC1) | IN12 (PC2) | **Timer 1 Capture Compare 4 event** |
| ADC2 | IN13 (PC3) | IN14 (PC4) | IN15 (PC5) | **Timer 8 TRGO event** |
| ADC3 | IN9 (PF3) | IN14 (PF4) | IN15 (PF5) | **Timer 2 TRGO event** |

三个 Rank 的 Sampling Time 都填 `15 Cycles`，Offset 填 `0`。

---

## 六、TIM12 —— 丝杠步进 STEP

`Timers → TIM12` → Channel1 = `PWM Generation CH1`（PB14）

| 参数 | 值 |
|---|---|
| Prescaler | `83`（→ 1 MHz） |
| Counter Mode | Up |
| Counter Period | `1000`（先随便填，运行时改） |
| PWM Mode | PWM mode 1，Pulse = 5（5 µs 脉宽） |

不开中断。频率由软件改 ARR 实现加减速。

---

## 七、GPIO

**输出**

| 引脚 | 标签 | 配置 |
|---|---|---|
| PE0 | NSLEEP_A | Output, Push Pull, **Low** |
| PE1 | NSLEEP_B | 同上 |
| PE2 | NSLEEP_C | 同上 |
| PB15 | STEP_DIR | Output, Push Pull, Low |
| PD7 | STEP_EN | Output, Push Pull, Low |
| PD12 | LED0 | Output（可选） |
| PD13 | LED1 | Output（可选） |

**输入**

| 引脚 | 标签 | 配置 |
|---|---|---|
| PE3 | NFAULT_A | Input, **Pull-up**, EXTI **Falling edge** |
| PE4 | NFAULT_B | 同上 |
| PE5 | NFAULT_C | 同上 |
| PE6~PE9 | LIMIT_1~4 | Input, Pull-up |

EXTI 三个都 Enable 中断。

---

## 八、通信

### USART6
`Connectivity → USART6` → Asynchronous，115200，8N1，`NVIC → USART6 global interrupt = Enable`（PG9/PG14）

### CAN1（可选，先配上不用也行）
`Connectivity → CAN1` → Activated
- Prescaler `6`，Time Quanta in Bit Segment 1 = `13`，Bit Segment 2 = `2`，SJW = `1` → 1 Mbps
- `NVIC → CAN1 RX0 interrupt = Enable`

---

## 九、NVIC 优先级

| 中断 | 抢占优先级 |
|---|---|
| TIM6_DAC_IRQn | **1** |
| TIM3 / TIM4 / TIM5 | **2** |
| EXTI3 / EXTI4 / EXTI9_5 | **3** |
| USART6 | **4** |
| CAN1_RX0 | **4** |

---

## 十、Project Manager

- Project Name：`PipeRobot_FOC`
- Project Location：`D:\Robot Cortorl\firmware`
- Toolchain / IDE：**`Makefile`**
- Code Generator：
  - ☑ Copy only the necessary library files
  - ☑ **Generate peripheral initialization as a pair of '.c/.h' files per peripheral**
  - ☑ Keep User Code when re-generating

点 **GENERATE CODE**。

---

## 十一、导入 VSCode + EIDE

1. VSCode 打开 `D:\Robot Cortorl\firmware\PipeRobot_FOC`
2. EIDE → 导入项目 → `Makefile`
3. EIDE → 工具链管理 → 安装 `GCC Arm Embedded`
4. 烧录配置 → `ST-Link`，芯片 `STM32F407ZGT6`
5. 编译出 `.elf` 即可

---

## 接线检查表（焊之前过一遍）

```
驱动器 A： PWM_U/V/W → PA8/PA9/PA10      Hall → PA6/PA7/PB0    SOx → PC0/PC1/PC2
驱动器 B： PWM_U/V/W → PC6/PC7/PC8       Hall → PB6/PB7/PB8    SOx → PC3/PC4/PC5
驱动器 C： PWM_U/V/W → PA5/PB3/PB10      Hall → PA0/PA1/PA2    SOx → PF3/PF4/PF5
nSLEEP  → PE0/PE1/PE2      nFAULT → PE3/PE4/PE5
步进      STEP→PB14  DIR→PB15  EN→PD7
串口      RX→PG9  TX→PG14 （接树莓派要交叉：板端 TX→树莓派 RX，板端 RX→树莓派 TX）
```

**三块驱动板必须共地，且和 MCU 共地。**
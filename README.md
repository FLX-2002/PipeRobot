# PipeRobot × `pcb-rules` — AI Agent 驱动的嘉立创 EDA 闭环硬件开发框架

> 参赛赛道：**AI Agent 赛道** ｜ 参赛话题：**`#嘉立创EDA AI生态热身赛`**
>
> 用「AI Agent + 审查门禁插件 + EasyEDA Pro CLI 自动化脚本」打通 **方案 → 原理图 → PCB → 独立审查 → 装配图 → 打样实测 → 固件闭环** 的完整硬件开发链路，并以四节管道检测机器人载板 **`F407_Carrier_2L`** 完成真实回板与无刷电机 FOC 闭环验证。

---

## 1. 解决什么问题

AI 辅助画板常见问题是「能生成草稿，但易违背工艺红线、改版后全量重审耗时、未审直接导出 Gerber 易打废板」。本项目围绕 **嘉立创 EDA 专业版 + EasyEDA CLI** 构建了一套可复用、可验证的工作流工具，并用真实多电机机器人项目完成端到端落地：

| 核心组件 | 位置 | 解决的问题 |
|---|---|---|
| **`pcb-rules` 审查门禁插件** | [`.agents/plugins/pcb-rules/`](.agents/plugins/pcb-rules/) | 固化原理图/PCB 画前红线、`schematic-tidy` 排版规范与 `pcb-pre-production-review` 分级审查 Skill |
| **自动化里程碑门禁 Hook** | [`hooks.json`](.agents/plugins/pcb-rules/hooks.json) / [`review_gate.py`](.agents/plugins/pcb-rules/scripts/review_gate.py) | 在执行 `easyeda pcb import-changes`（门禁 A）和 `export-gerber`（门禁 B）前自动校验放行状态，未通过即拦截 |
| **增量基线判档器** | [`diff_baseline.py`](.agents/plugins/pcb-rules/scripts/diff_baseline.py) | 对比 EasyEDA 原理图/PCB JSON 快照，自动输出变更范围与审查档位（`light` / `incremental` / `full`） |
| **脚本化画板与装配图工具** | [`hardware/F407_Carrier_2L/work/`](hardware/F407_Carrier_2L/work/) / [`tools/`](hardware/F407_Carrier_2L/tools/) | 记录从选型、连线、布局、布线、铺铜、DRC 到顶面贴片位号图/清单自动生成的完整工程脚本 |
| **真实硬件与固件闭环验证** | [`hardware/F407_Carrier_2L/`](hardware/F407_Carrier_2L/) / [`firmware/piperobot/`](firmware/piperobot/) | `99.8 × 99.8 mm` 2 层四电机载板打样回板、上电测试与 C 路无刷电机 Hall FOC 闭环实测通过 |

---

## 2. 项目文档导航（赛事提交材料）

| 文档 | 内容说明 |
|---|---|
| [docs/01_整体方案设计.md](docs/01_整体方案设计.md) | 整机拓扑（4 节 11 电机）、器件选型约束、实测参数与通信框架（v2.0） |
| [docs/02_目标验收表.md](docs/02_目标验收表.md) | 对照立项目标的验收项、证据路径与当前完成状态（如实标注待补项） |
| [docs/03_测试案例与复现.md](docs/03_测试案例与复现.md) | **4 个可独立运行的实测案例**（正常 / 边界 / 异常拦截 / 闭环放行）与预期输出 |
| [docs/04_模型验证记录.md](docs/04_模型验证记录.md) | 模型厂商与版本验证记录（Google Gemini Neon，含复现命令） |
| [hardware/F407_Carrier_2L/装配图/贴片位号清单.md](hardware/F407_Carrier_2L/装配图/贴片位号清单.md) | 由 EasyEDA 现场回读数据自动生成的 76 位号贴片与焊接清单 |

---

## 3. 环境要求与安装步骤

### 3.1 基础复现环境（运行插件测试案例）

- **Python 3.10+**（核心门禁与差分判档脚本 `diff_baseline.py`、`review_gate.py` 仅依赖标准库，**零第三方依赖**）
- 若需重新生成装配图 PNG，另需安装 `Pillow`（脚本默认读取 Windows 系统字体 `C:\Windows\Fonts`）：

```powershell
git clone https://github.com/FLX-2002/PipeRobot.git
cd PipeRobot
python --version
python -m pip install pillow   # 仅在运行 render_assembly_map.py 时需要
```

### 3.2 完整 EDA 联动环境（可选，实机画板与导板）

- 安装并打开 **嘉立创 EDA 专业版**
- 安装并配置 `easyeda-agent`（`easyeda` CLI / daemon / 连接器），确保 `easyeda` 命令在 `PATH` 中可用
- 将 [`.agents/plugins/pcb-rules/`](.agents/plugins/pcb-rules/) 挂载到支持 `PreToolUse` Hook 与 Skill 的 Agent 宿主中

---

## 4. 快速复现（可运行测试案例）

以下命令均已在仓库根目录实测通过；详细输出见 [docs/03_测试案例与复现.md](docs/03_测试案例与复现.md)。

| 案例 | 类型 | 运行命令（PowerShell） | 预期结果 |
|---|---|---|---|
| **案例 1** | 正常 · 全量变更判档 | `python .agents/plugins/pcb-rules/scripts/diff_baseline.py --kind pcb --project PipeRobot --baseline hardware/F407_Carrier_2L/work/review/pcb.json --current hardware/F407_Carrier_2L/work/review_v2/pcb.json` | JSON 返回 `"tier": "full"`，`changed_nets` 共 19 个，`changed_lines: 129`，`changed_vias: 16` |
| **案例 2** | 边界 · 零电气变更 | `python .agents/plugins/pcb-rules/scripts/diff_baseline.py --kind sch --project PipeRobot --baseline hardware/F407_Carrier_2L/work/review/sch_3fbf7a910a2428c3.json --current hardware/F407_Carrier_2L/work/review_v2/sch_3fbf7a910a2428c3.json` | JSON 返回 `"tier": "light"`，0 电气/引脚/型号变化 |
| **案例 3** | 异常 · 未过门禁拦截 | `'{"toolCall":{"name":"run_command","args":{"CommandLine":"easyeda pcb export-gerber --project PipeRobot"}}}' \| python .agents/plugins/pcb-rules/scripts/review_gate.py` | JSON 返回 `"decision": "deny"` 并提示先完成门禁 B（PCB）审查 |
| **案例 4** | 正常 · 登记通过放行 | 见 [docs/03_测试案例与复现.md#案例-4](docs/03_测试案例与复现.md#案例-4)（`--record-pass` + `review_gate.py`） | 返回 `"recorded": true`，随后 `review_gate.py` 返回 `{}` 放行 |

---

## 5. AI 协同开发工作流

```text
需求与器件规格书 ──► AI Agent（方案与引脚规划，写入硬约束）
                        │
                        ▼
嘉立创 EDA 专业版 ◄── easyeda-agent CLI/脚本（原理图连线 · 布局 · 布线 · 铺铜 · 丝印）
                        │
                        ▼
   pcb-rules 插件 ◄── 门禁 A（原理图） / 门禁 B（PCB）
   (diff_baseline.py + review_gate.py + 三档增量审查)
                        │
                        ▼
   装配图自动生成 ──► 打样回板与上电验证 ──► STM32F407 Hall FOC 闭环实测通过
```

| 阶段 | 执行方式 | 核心产出 |
|---|---|---|
| 需求与选型 | AI Agent + 规格书核对 | [docs/01_整体方案设计.md](docs/01_整体方案设计.md)、引脚与电压/增益硬约束 |
| 原理图设计 | AI Agent + `easyeda-agent` + `schematic-tidy` | 模块化原理图、网表回读校验、`sch_drc` 零错误记录 |
| PCB 设计 | AI Agent + `easyeda-agent` + 独立复审 | 2 层 `99.8 × 99.8 mm` 载板、`pcb_drc.json`（`passed: true, violations: []`） |
| 审查门禁 | `pcb-rules`（`hooks.json` + `diff_baseline.py`） | `review/` 与 `review_v2/` 基线快照及自动判档 |
| 装配辅助 | `render_assembly_map.py` | 顶面全景与 5 张分区贴片位号图、`位号总表.csv`、`贴片位号清单.md` |
| 固件与实测 | AI Agent + 实板调参 | C 路 Hall FOC 闭环跑通（`0 / 2000 / 8000 rpm` 平稳运行） |

---

## 6. 工程案例：PipeRobot 管道检测机器人

### 6.1 系统拓扑

四节机械串联，电气上划分为 **3 个 STM32F407 节点**（4 + 3 + 4 = **11 个无刷电机**）：

```text
树莓派 (SPI 主机)
   │  SPI2 全双工（一帧下发 11 路指令 / 回传 11 路状态）
   ▼
2 号板（第 2、3 节合用 · 3 电机，中间网关）
   ├─► CAN1 ──► 1 号板（第 1 节 · 动力节 A · 4 电机）
   └─► CAN1 ──► 3 号板（第 4 节 · 动力节 B · 4 电机）
```

<p align="center">
  <img src="docs/管道机器人控制架构示意图_学术风.png" alt="PipeRobot 控制架构示意图" width="88%" />
</p>

### 6.2 核心硬件：`F407_Carrier_2L`（现行主力，已打样实测）

- **板型与工艺**：**99.8 × 99.8 mm** 2 层板（卡在 ≤ 100×100 mm 常规档），76 颗器件（50 顶面 SMD + 26 插件）
- **主控与驱动**：`STM32F407ZG-P1` 核心板 + 4 路 SimpleFOC Mini V2（TI `DRV8316C`，`GAIN=GND → 0.15 V/A`）
- **电机与保护**：
  - 行走（A/B/C 路）：鸣志 `ECU22032H24-S003 + PG22M-0546`（15 V 额定、545.84:1、2 极 / `PP=1`、额定 `2 N·m / 0.44 A`）；24 V 母线供电，`PF6` 电压采样，固件 `V_LIMIT = 8.5 V` 限压保护
  - 撑开丝杠（D 路）：鸣志 `ECU30064H24-S102 + M24-1024 + PG32M-0103`（24 V、102.84:1、`5 N·m / 2.74 A`、`0.4 Ω / 95.8 µH`、1024 线差分编码器接 `J_ENC_D / TIM4`）；须单独用低对齐电压（`0.25–0.35 V`）并限流 `≤ 2.2–2.5 A`
- **外设接口**：3 路 Hall（A/B/C，`4.7 kΩ` 上拉）、D 路差分编码器（`AM26LV32IDR` → `TIM4`）、板载 `CAN1`（`SN65HVD230DR`）与 `USART1` 调试串口（`115200 8N1`）
- **历史方案归档**：[`hardware/BLDC_3Motor_FOC_Driver/`](hardware/BLDC_3Motor_FOC_Driver/)（早期 4 层板，保留原理图 PDF、Gerber、BOM、CPL）

<p align="center">
  <img src="hardware/F407_Carrier_2L/装配图/01_全景_顶面位号.png" alt="F407_Carrier_2L 顶面位号全景图" width="76%" />
</p>

### 6.3 固件与实测状态

- **控制环**：`TIM2` 20 kHz 中心对齐 PWM + `ADC1` 注入采样 + `TIM6` 10 kHz FOC 控制环
- **保护与调参**：对齐 → 开环标定 → 闭环、`4000 rpm/s` 斜坡、Hall 2 拍消抖、`1.5 A / 0.5 ms` 过流与堵转保护
- **串口命令（`USART1`, `115200 8N1`）**：`t` 静态使能（排查 ADC/电压）、`e` 使能、`d` 停机、`m<rpm>` 设转速、`c` 重标定、`s` 状态、`?` 帮助
- **已验证指标**：
  - 12 V / 24 V 空板上电静态电流 `0.00 A`，`PF6` 采样 12 V → `1.09 V`、24 V → `2.18 V`
  - **C 路单电机 Hall FOC 闭环在 `0 / 2000 / 8000 rpm` 实测平稳运行**（空载 `iq ≈ 70 mA`、`id ≈ 0 mA`）

---

## 7. 仓库目录

```text
.agents/plugins/pcb-rules/         EasyEDA 审查门禁插件（规则、Skill、Hook、差分判档脚本）
docs/
  ├── 01_整体方案设计.md           系统方案（v2.0）
  ├── 02_目标验收表.md             赛事目标验收表与证据索引
  ├── 03_测试案例与复现.md         可运行测试案例与实测输出
  ├── 04_模型验证记录.md           模型兼容性验证记录（Google Gemini Neon）
  ├── evidence/                    可复现 CLI 验证输出日志（JSON）
  └── _archive/                    历史方案版本归档（v0.2 / v1.0）
firmware/piperobot/                STM32F407 固件（CubeMX + Makefile + EIDE）
hardware/
  ├── F407_Carrier_2L/             现行 2 层四电机载板（output 制造包、脚本、review 快照、装配图）
  └── BLDC_3Motor_FOC_Driver/      早期 4 层三电机驱动板（归档，含原理图/BOM/CPL/Gerber）
```

---

## 8. 当前进度与待完善项

- ✅ `pcb-rules` 插件（画前红线、`schematic-tidy`、`pcb-pre-production-review`、`review_gate.py`、`diff_baseline.py`）已完成并跑通 4 个可复现测试案例（原始 JSON 输出归档于 [`docs/evidence/`](docs/evidence/)）
- ✅ `F407_Carrier_2L` 完成两轮审校（`review_v2/pcb_drc.json` 零违例）、打样回板、供电验证，并已导出完整制造包（[`hardware/F407_Carrier_2L/output/`](hardware/F407_Carrier_2L/output/)：`.epro2` / 原理图 PDF / `BOM.csv` / `CPL.csv` / `Gerber.zip`）
- ✅ C 路单电机 Hall FOC 闭环实测跑通（`0 / 2000 / 8000 rpm`）
- ✅ `BLDC_3Motor_FOC_Driver`（AI 辅助设计的 4 层一体化对比方案）已归档完整制造文件（含 `.epro2` / 原理图 PDF / BOM / CPL / Gerber）
- 🟡 **赛事材料收尾**：已记录模型 `Google / Gemini Neon` 与 `AI Agent 赛道`（原始 CLI 验证日志已归档）；**待补**正式演示视频链接（带 `#嘉立创EDA AI生态热身赛`），可选补 1 张 `Gemini Neon` 界面调用截图
- ⬜ **整机后续开发**：A / B / D 通道与 `TIM4` / `CAN1` / `SPI2` 验证、4 路并行 FOC 整合与树莓派上位机联调

---

## 9. 声明与参赛信息

- 参赛话题：`#嘉立创EDA AI生态热身赛`
- `资料/`（原厂规格书）、`*.zip`、本地临时状态 `.agents/plugins/pcb-rules/state/` 与未剪辑草稿视频不随仓库分发。
- 开源协议：待作者指定（仓库公开供赛事评审与复现使用）。

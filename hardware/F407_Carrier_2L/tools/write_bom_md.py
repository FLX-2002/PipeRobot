#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成 F407_Carrier_2L 贴片位号清单（md + csv）。数据来自 work/assembly/*.json。"""
import json, math, os, csv, collections

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
WORK = os.path.join(ROOT, "work", "assembly")
OUT = os.path.join(ROOT, "装配图")
MIL = 0.0254

pcb = json.load(open(os.path.join(WORK, "pcb.json"), encoding="utf-8-sig"))
sch = json.load(open(os.path.join(WORK, "sch_list.json"), encoding="utf-8-sig"))

sinfo = {}
for c in sch["result"]["components"]:
    if c.get("componentType") == "part" and c.get("designator"):
        op = c.get("otherProperty", {})
        sinfo[c["designator"]] = dict(val=(op.get("Value") or "").strip(),
                                      mpn=(c.get("manufacturerId") or "").strip(),
                                      fp=(c.get("footprint", {}).get("name") or "").strip(),
                                      lcsc=(c.get("supplierId") or "").strip())

H = max(p[1] for p in pcb["outline"]["points"])
W = max(p[0] for p in pcb["outline"]["points"])

comps = []
for c in pcb["components"]:
    d = c["designator"]
    pads = []
    for p in c.get("pads", []):
        hole = 0.0
        hl = p.get("hole")
        if hl and len(hl) >= 2:
            hole = float(hl[1]) * MIL
        pads.append(dict(num=str(p.get("padNumber", "")), net=p.get("net", ""),
                         x=p["x"] * MIL, y=(H - p["y"]) * MIL, hole=hole))
    cx, cy = c["x"] * MIL, (H - c["y"]) * MIL
    tht = any(p["hole"] > 0 for p in pads)
    s = sinfo.get(d, {})
    und = s.get("val") or ""
    if not und and d.startswith("U"):
        und = s.get("mpn", "")
    if not und and d == "D_TVS":
        und = s.get("mpn", "")
    comps.append(dict(ref=d, x=cx, y=cy, rot=c.get("rotation", 0), tht=tht, pads=pads,
                      val=s.get("val", ""), mpn=s.get("mpn", ""), fp=s.get("fp", ""),
                      lcsc=s.get("lcsc", ""), und=und))

comps.sort(key=lambda c: c["ref"])


def dir_word(dx, dy):
    ang = math.degrees(math.atan2(dy, dx))
    if -22.5 <= ang < 22.5: return "右端"
    if 22.5 <= ang < 67.5: return "右下"
    if 67.5 <= ang < 112.5: return "下侧"
    if 112.5 <= ang < 157.5: return "左下"
    if ang >= 157.5 or ang < -157.5: return "左端"
    if -157.5 <= ang < -112.5: return "左上"
    if -112.5 <= ang < -67.5: return "上侧"
    return "右上"


def pin1(c):
    one = [p for p in c["pads"] if p["num"] == "1"]
    if not one:
        return None
    return one[0]


def pin1_dir(c):
    p = pin1(c)
    if not p:
        return ""
    return dir_word(p["x"] - c["x"], p["y"] - c["y"])


# ---------- CSV ----------
with open(os.path.join(OUT, "位号总表.csv"), "w", newline="", encoding="utf-8-sig") as f:
    w = csv.writer(f)
    w.writerow(["位号", "类型", "值/型号", "封装", "立创编号", "X(mm)", "Y(mm)", "旋转", "1脚位置(顶视)", "1脚网络"])
    for c in comps:
        p1 = pin1(c)
        w.writerow([c["ref"], "插件" if c["tht"] else "SMD", c["und"], c["fp"], c["lcsc"],
                    f"{c['x']:.2f}", f"{c['y']:.2f}", c["rot"], pin1_dir(c),
                    p1["net"] if p1 else ""])

# ---------- MD ----------
smd = [c for c in comps if not c["tht"]]
tht = [c for c in comps if c["tht"]]

def tbl(rows, cols):
    out = ["| " + " | ".join(cols) + " |", "|" + "|".join(["---"] * len(cols)) + "|"]
    for r in rows:
        out.append("| " + " | ".join(str(x) for x in r) + " |")
    return "\n".join(out)


L = []
A = L.append
A("# F407_Carrier_2L 顶面贴片位号清单")
A("")
A("- 板：`PipeRobot_F103_Carrier_2L` · 99.8 × 99.8 mm · 2 层 · **单面贴片：50 个 SMD 全在顶面** + 26 个插件")
A("- 数据：`easyeda pcb dump` + `easyeda sch list`（2026-12-20 回读，76 个位号）")
A("- 坐标：顶视（与实物同向、丝印正读），原点在板左上角，单位 mm")
A("")
A("## 配套图（同目录）")
A("")
A("| 图 | 内容 |")
A("|---|---|")
A("| `01_全景_顶面位号.png` | 全板 76 个位号 |")
A("| `02_左上_5V输入_编码器_核心板座.png` | 5V 输入、编码器接收、两排核心板插座 |")
A("| `03_右上_DRV_A_B_采样.png` | 电机 A/B 驱动插座 + 电流采样 RC |")
A("| `04_右中_DRV_C_D_采样.png` | 电机 C/D 驱动插座 + 电流采样 RC |")
A("| `05_左下_CAN_UART_Hall.png` | CAN/UART、Hall 接口 + 上拉、母线采样 |")
A("| `06_右下_电源输入_470uF_端子.png` | XT30→F1→TVS、4×470uF、4 路功率端子 |")
A("")
A("## 分区速查（顶视）")
A("")
A("| 区域 | 大致范围 (x, y mm) | 主要位号 |")
A("|---|---|---|")
A("| 左上 | x 0~40, y 0~35 | `J_5V_IN` `C_5V_MCU` `U_ENC` `C_ENC` `R_ENC_A/B/I` |")
A("| 左中 | x 0~45, y 2~76 | 核心板插座 `H_B1/H_B2`（最左 2 列）、`H_A1/H_A2`（中间 2 列） |")
A("| 右上 | x 46~99, y 0~20 | `J_DRV_A/B`、`R_CS1~3_A/B`、`C_CS1~3_A/B`、`R_EN_A/B` |")
A("| 右中 | x 46~99, y 30~52 | `J_DRV_C/D`、`R_CS1~3_C/D`、`C_CS1~3_C/D`、`R_EN_C/D` |")
A("| 左下 | x 0~52, y 60~99 | `U_CAN` `C_CAN` `R_CAN_TERM` `JP_CAN` `J_UART` `J_CAN`、`R_PU1~3_A/B/C`、`J_HALL_A/B/C`、`C_VS` `R_VS1` `R_VS2` |")
A("| 右下 | x 46~99, y 55~99 | `J_PWR_IN` `F1` `D_TVS`、`C_DRV_A~D`、`J_PWR_A~D`、`J_ENC_D` |")
A("")
A("## 1. 芯片 / 二极管（极性件，共 3 个）")
A("")
rows = []
for c in smd:
    if c["ref"].startswith(("U", "D")):
        p1 = pin1(c)
        rows.append([f"`{c['ref']}`", c["und"], c["fp"], f"{c['x']:.1f}, {c['y']:.1f}",
                     pin1_dir(c) + (f"（1 脚 = {p1['net']}）" if p1 and p1["net"] else "")])
A(tbl(rows, ["位号", "型号", "封装", "位置 (x, y)", "1 脚位置（顶视）"]))
A("")
A("- `D_TVS` = SMBJ26A 单向 TVS：**阴极（色带端）在左端**（接 VM_24V），右端接 GND。")
A("- `U_CAN` SN65HVD230DR：1 脚在**左下角**（1 脚 = CAN1_TX）。")
A("- `U_ENC` AM26LV32IDR：1 脚在**右下角**（1 脚 = ENC_A_N）。")
A("")
A("## 2. 电容")
A("")
rows = []
for c in smd:
    if c["ref"].startswith("C"):
        rows.append([f"`{c['ref']}`", c["val"], c["fp"], f"{c['x']:.1f}, {c['y']:.1f}"])
rows.sort(key=lambda r: (r[1], r[0]))
A(tbl(rows, ["位号", "容值", "封装", "位置 (x, y)"]))
A("")
A("（0805 陶瓷电容无极性，方向随意）")
A("")
A("## 3. 电阻")
A("")
rows = []
for c in smd:
    if c["ref"].startswith("R"):
        rows.append([f"`{c['ref']}`", c["val"], c["fp"], f"{c['x']:.1f}, {c['y']:.1f}"])
rows.sort(key=lambda r: (r[1], r[0]))
A(tbl(rows, ["位号", "阻值", "封装", "位置 (x, y)"]))
A("")
A("（电阻无极性，方向随意）")
A("")
A("## 4. 插件（THT，最后焊，不贴片）")
A("")
rows = []
for c in tht:
    p1 = pin1(c)
    rows.append([f"`{c['ref']}`", c["und"], c["fp"], f"{c['x']:.1f}, {c['y']:.1f}",
                 pin1_dir(c) + (f"（1 脚 = {p1['net']}）" if p1 and p1["net"] else "")])
A(tbl(rows, ["位号", "型号/值", "封装", "位置 (x, y)", "1 脚位置（顶视）"]))
A("")
A("- `C_DRV_A~D` 470uF 电解电容：**+ 极在右端**（接 VM_24V），左端 GND（图上红点 = +）。")
A("- `J_PWR_A~D` 接线端子、`J_PWR_IN` XT30 有丝印 “+ / −” 标识，按丝印装。")
A("")
A("## 5. 成对关系（便于核对）")
A("")
A("| 通道 | 驱动插座 | 电流采样 R (330Ω) | 电流采样 C (1nF) | 使能 R (10kΩ) | 470uF | 功率端子 | Hall 上拉 (4.7kΩ) |")
A("|---|---|---|---|---|---|---|---|")
A("| A | `J_DRV_A` | `R_CS1_A` `R_CS2_A` `R_CS3_A` | `C_CS1_A` `C_CS2_A` `C_CS3_A` | `R_EN_A` | `C_DRV_A` | `J_PWR_A` | `R_PU1_A` `R_PU2_A` `R_PU3_A` + `J_HALL_A` |")
A("| B | `J_DRV_B` | `R_CS1_B` `R_CS2_B` `R_CS3_B` | `C_CS1_B` `C_CS2_B` `C_CS3_B` | `R_EN_B` | `C_DRV_B` | `J_PWR_B` | `R_PU1_B` `R_PU2_B` `R_PU3_B` + `J_HALL_B` |")
A("| C | `J_DRV_C` | `R_CS1_C` `R_CS2_C` `R_CS3_C` | `C_CS1_C` `C_CS2_C` `C_CS3_C` | `R_EN_C` | `C_DRV_C` | `J_PWR_C` | `R_PU1_C` `R_PU2_C` `R_PU3_C` + `J_HALL_C` |")
A("| D | `J_DRV_D` | `R_CS1_D` `R_CS2_D` `R_CS3_D` | `C_CS1_D` `C_CS2_D` `C_CS3_D` | `R_EN_D` | `C_DRV_D` | `J_PWR_D` | `J_ENC_D` + `R_ENC_A/B/I` + `U_ENC` |")
A("")
A("## 6. 数量核对")
A("")
cnt = collections.Counter(c["und"] or c["fp"] for c in smd)
A("| 器件 | 数量 |")
A("|---|---|")
for k, v in sorted(cnt.items(), key=lambda kv: (-kv[1], kv[0])):
    A(f"| {k} | {v} |")
A(f"| **SMD 合计** | **{len(smd)}** |")
A(f"| 插件 THT 合计 | {len(tht)} |")
A("")

open(os.path.join(OUT, "贴片位号清单.md"), "w", encoding="utf-8").write("\n".join(L))
print("written", len(L), "lines")

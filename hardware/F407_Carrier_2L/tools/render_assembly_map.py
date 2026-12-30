#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""F407_Carrier_2L (PipeRobot_F103_Carrier_2L) 顶面贴片位号图 + 清单。

数据来源：easyeda 现场回读
  work/assembly/pcb.json      easyeda pcb dump（76 个器件、焊盘、板框）
  work/assembly/sch_list.json easyeda sch list --all-pages（值/型号/封装）
坐标：dump 为 mil、y 向上；本脚本统一转成顶视 mm（x 向右，y 向下）。
"""
import json, math, os, csv
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
WORK = os.path.join(ROOT, "work", "assembly")
OUT = os.path.join(ROOT, "装配图")
PCB = os.path.join(WORK, "pcb.json")
SCH = os.path.join(WORK, "sch_list.json")

FONT_DIR = r"C:\Windows\Fonts"
F_CN = os.path.join(FONT_DIR, "msyh.ttc")
F_CN_B = os.path.join(FONT_DIR, "msyhbd.ttc")
F_EN = os.path.join(FONT_DIR, "arialbd.ttf")
F_EN_R = os.path.join(FONT_DIR, "arial.ttf")

MIL = 0.0254

PALETTE = {
    "U": ((255, 214, 170), (176, 82, 0)),
    "D": ((222, 206, 255), (84, 38, 168)),
    "C": ((204, 228, 255), (24, 86, 156)),
    "R": ((212, 240, 206), (36, 116, 44)),
    "J": ((238, 238, 238), (110, 110, 110)),
}


def cat(ref):
    if ref.startswith(("J", "H", "JP", "F")):
        return "J"
    return ref[0] if ref[0] in "UDCR" else "J"


def load():
    pcb = json.load(open(PCB, encoding="utf-8-sig"))
    sch = json.load(open(SCH, encoding="utf-8-sig"))

    sinfo = {}
    for c in sch["result"]["components"]:
        if c.get("componentType") == "part" and c.get("designator"):
            op = c.get("otherProperty", {})
            sinfo[c["designator"]] = dict(
                val=(op.get("Value") or "").strip(),
                mpn=(c.get("manufacturerId") or "").strip(),
                fp=(c.get("footprint", {}).get("name") or "").strip(),
                lcsc=(c.get("supplierId") or "").strip(),
            )

    H = max(p[1] for p in pcb["outline"]["points"])
    W = max(p[0] for p in pcb["outline"]["points"])
    outline = [(p[0] * MIL, (H - p[1]) * MIL) for p in pcb["outline"]["points"]]

    comps = {}
    for c in pcb["components"]:
        d = c["designator"]
        pads = []
        for p in c.get("pads", []):
            px, py = p["x"] * MIL, (H - p["y"]) * MIL
            hole = 0.0
            hl = p.get("hole")
            if hl and len(hl) >= 2:
                hole = float(hl[1]) * MIL
            pads.append(dict(num=str(p.get("padNumber", "")), net=p.get("net", ""),
                             x=px, y=py, w=p["width"] * MIL, h=p["height"] * MIL,
                             rot=float(p.get("rotation", 0) or 0),
                             shape=p.get("shape", ["RECT"])[0], hole=hole))
        bb = c.get("bbox") or {}
        comps[d] = dict(
            ref=d, x=c["x"] * MIL, y=(H - c["y"]) * MIL, rot=c.get("rotation", 0),
            bbox=(bb["minX"] * MIL, (H - bb["maxY"]) * MIL, bb["maxX"] * MIL, (H - bb["minY"]) * MIL),
            pads=pads, tht=any(p["hole"] > 0 for p in pads),
            val=sinfo.get(d, {}).get("val", ""), mpn=sinfo.get(d, {}).get("mpn", ""),
            fp=sinfo.get(d, {}).get("fp", ""), lcsc=sinfo.get(d, {}).get("lcsc", ""),
            device=c.get("device", ""),
        )
    return comps, outline, W * MIL, H * MIL


FONT_CACHE = {}


def font(path, size):
    k = (path, size)
    if k not in FONT_CACHE:
        FONT_CACHE[k] = ImageFont.truetype(path, size)
    return FONT_CACHE[k]


def value_text(c):
    """图上显示的短值"""
    if c["val"]:
        return c["val"]
    if c["ref"].startswith("U"):
        return c["mpn"]
    if c["ref"] == "D_TVS":
        return c["mpn"]
    return ""


def render(comps, outline, bw, bh, view, scale, out_path, title, subtitle, show_value=False):
    x0, y0, x1, y1 = view
    ML, MT, MR, MB = 36, 104, 36, 100
    W = int(ML + (x1 - x0) * scale + MR)
    Hh = int(MT + (y1 - y0) * scale + MB)
    img = Image.new("RGB", (W, Hh), (255, 255, 255))
    d = ImageDraw.Draw(img)

    def P(x, y):
        return (ML + (x - x0) * scale, MT + (y - y0) * scale)

    d.text((ML, 14), title, font=font(F_CN_B, 30), fill=(16, 40, 52))
    d.text((ML, 62), subtitle, font=font(F_CN, 17), fill=(64, 85, 97))

    # 板框
    d.polygon([P(*p) for p in outline], fill=(244, 249, 250))
    d.line([P(*p) for p in outline] + [P(*outline[0])], fill=(70, 96, 108), width=3)

    vis = {}
    for ref, c in comps.items():
        bx0, by0, bx1, by1 = c["bbox"]
        if bx1 < x0 or bx0 > x1 or by1 < y0 or by0 > y1:
            continue
        vis[ref] = c

    # 器件包络
    for ref, c in vis.items():
        fill, edge = PALETTE[cat(ref)]
        a = P(c["bbox"][0], c["bbox"][1]); b = P(c["bbox"][2], c["bbox"][3])
        if c["tht"]:
            d.rounded_rectangle([a[0], a[1], b[0], b[1]], radius=3, fill=(236, 236, 236),
                                outline=(120, 120, 120), width=2)
        else:
            d.rounded_rectangle([a[0], a[1], b[0], b[1]], radius=3, fill=fill, outline=edge, width=1)

    # 焊盘
    for ref, c in vis.items():
        for p in c["pads"]:
            cx, cy = P(p["x"], p["y"])
            w = p["w"] * scale; h = p["h"] * scale
            # dump 的 width/height 已是板坐标下的最终轴对齐尺寸（0/90/180/270 旋转已折算）
            box = [cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2]
            if p["shape"] == "ELLIPSE":
                d.ellipse(box, fill=(216, 172, 92), outline=(140, 104, 44))
            elif p["shape"] == "OVAL":
                d.rounded_rectangle(box, radius=min(w, h) / 2, fill=(226, 184, 108), outline=(150, 116, 56))
            else:
                d.rounded_rectangle(box, radius=min(w, h) * 0.18, fill=(226, 184, 108), outline=(150, 116, 56))
            if p["hole"] > 0:
                hr = p["hole"] * scale / 2
                d.ellipse([cx - hr, cy - hr, cx + hr, cy + hr], fill=(255, 255, 255), outline=(120, 90, 40))

    # 1 脚 / 极性端
    for ref, c in vis.items():
        if cat(ref) == "R" or ref == "F1":
            continue
        if not (cat(ref) in ("U", "D", "J") or ref.startswith("C_DRV")):
            continue
        one = [p for p in c["pads"] if p["num"] == "1"]
        if one:
            px, py = P(one[0]["x"], one[0]["y"])
            rr = max(2.4, scale * 0.10)
            d.ellipse([px - rr, py - rr, px + rr, py + rr], fill=(214, 40, 40), outline=(140, 16, 16))

    # 标签
    for ref, c in vis.items():
        a = P(c["bbox"][0], c["bbox"][1]); b = P(c["bbox"][2], c["bbox"][3])
        cx, cy = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        fs = max(9, int(scale * 0.44))
        if ref.startswith(("U", "D")):
            fs = max(10, int(scale * 0.50))
        f1 = font(F_EN, fs)
        vt = value_text(c) if show_value else ""
        col = (88, 88, 88) if c["tht"] and cat(ref) == "J" else (18, 32, 40)
        if vt and not c["tht"]:
            f2 = font(F_EN_R, max(9, int(scale * 0.30)))
            d.text((cx, cy - fs * 0.50), ref, font=f1, fill=col, anchor="mm",
                   stroke_width=2, stroke_fill=(255, 255, 255))
            d.text((cx, cy + fs * 0.62), vt, font=f2, fill=(60, 70, 80), anchor="mm",
                   stroke_width=2, stroke_fill=(255, 255, 255))
        elif vt and c["tht"]:
            f2 = font(F_EN_R, max(9, int(scale * 0.30)))
            d.text((cx, cy - fs * 0.50), ref, font=f1, fill=col, anchor="mm",
                   stroke_width=2, stroke_fill=(255, 255, 255))
            d.text((cx, cy + fs * 0.62), vt, font=f2, fill=(60, 70, 80), anchor="mm",
                   stroke_width=2, stroke_fill=(255, 255, 255))
        else:
            d.text((cx, cy), ref, font=f1, fill=col, anchor="mm",
                   stroke_width=2, stroke_fill=(255, 255, 255))

    # 遮挡：视窗外区域刷白（保证图例干净）
    d.rectangle([0, 0, W, MT], fill=(255, 255, 255))
    d.rectangle([0, MT + (y1 - y0) * scale, W, Hh], fill=(255, 255, 255))
    d.rectangle([0, 0, ML, Hh], fill=(255, 255, 255))
    d.rectangle([ML + (x1 - x0) * scale, 0, W, Hh], fill=(255, 255, 255))
    d.rectangle([ML, MT, ML + (x1 - x0) * scale, MT + (y1 - y0) * scale], outline=(170, 180, 186), width=1)

    # 重新写标题
    d.text((ML, 14), title, font=font(F_CN_B, 30), fill=(16, 40, 52))
    d.text((ML, 62), subtitle, font=font(F_CN, 17), fill=(64, 85, 97))

    # 图例
    ly = Hh - MB + 22
    lx = ML
    legend = [("U", "芯片 U"), ("D", "二极管 D"), ("C", "电容 C"), ("R", "电阻 R"), ("J", "插件 (不贴片)")]
    for k, lab in legend:
        fill, edge = PALETTE[k]
        d.rectangle([lx, ly, lx + 22, ly + 20], fill=fill, outline=edge, width=2)
        d.text((lx + 30, ly + 1), lab, font=font(F_CN, 17), fill=(40, 60, 70))
        lx += 30 + int(d.textlength(lab, font=font(F_CN, 17))) + 26
    d.ellipse([lx + 4, ly + 2, lx + 18, ly + 16], fill=(214, 40, 40))
    d.text((lx + 26, ly + 1), "红点 = 1 脚 / 极性端（电解电容为 + 极）", font=font(F_CN, 17), fill=(40, 60, 70))
    d.text((ML, ly + 34), "贴片面：顶面 TOP；顶视方向（与实物同向，丝印正读）· SMD 50 个 + 插件 26 个",
           font=font(F_CN, 16), fill=(90, 105, 115))

    img.save(out_path, optimize=True)
    print("saved", os.path.basename(out_path), img.size)


def main():
    comps, outline, bw, bh = load()
    os.makedirs(OUT, exist_ok=True)
    n_smd = sum(1 for c in comps.values() if not c["tht"])
    n_tht = len(comps) - n_smd
    sub = f"PipeRobot F407/F103 Carrier 2L · {bw:.1f} × {bh:.1f} mm · {n_smd} 个 SMD + {n_tht} 个插件 · 顶视"

    render(comps, outline, bw, bh, (0, 0, bw, bh), 17.5,
           os.path.join(OUT, "01_全景_顶面位号.png"),
           "① 全景：顶面位号图", sub + " · 仅标位号")

    render(comps, outline, bw, bh, (0, 0, 52, 42), 32,
           os.path.join(OUT, "02_左上_5V输入_编码器_核心板座.png"),
           "② 左上：5V 输入 / 编码器接收 / 核心板插座", "U_ENC、C_ENC、R_ENC_x、J_5V_IN、C_5V_MCU、H_B1/B2、H_A1/A2", show_value=True)

    render(comps, outline, bw, bh, (46, 0, bw, 20.5), 34,
           os.path.join(OUT, "03_右上_DRV_A_B_采样.png"),
           "③ 右上：电机 A / B 驱动插座 + 电流采样 RC",
           "R_CS1~3、C_CS1~3（A 在左组、B 在右组）、R_EN_A/B、J_DRV_A/B", show_value=True)

    render(comps, outline, bw, bh, (46, 30, bw, 52), 34,
           os.path.join(OUT, "04_右中_DRV_C_D_采样.png"),
           "④ 右中：电机 C / D 驱动插座 + 电流采样 RC",
           "R_CS1~3、C_CS1~3（C 在左组、D 在右组）、R_EN_C/D、J_DRV_C/D", show_value=True)

    render(comps, outline, bw, bh, (0, 60, 52, bh), 30,
           os.path.join(OUT, "05_左下_CAN_UART_Hall.png"),
           "⑤ 左下：CAN / UART / Hall 接口 / 母线电压采样",
           "U_CAN、C_CAN、R_CAN_TERM、JP_CAN、J_UART、J_CAN、R_PU1~3_x、J_HALL_x、C_VS、R_VS1/2", show_value=True)

    render(comps, outline, bw, bh, (46, 52, bw, bh), 30,
           os.path.join(OUT, "06_右下_电源输入_470uF_端子.png"),
           "⑥ 右下：电源输入（XT30→F1→TVS）/ 4×470uF / 4 路功率端子",
           "J_PWR_IN、F1、D_TVS、C_DRV_A~D、J_PWR_A~D、J_ENC_D", show_value=True)


if __name__ == "__main__":
    main()

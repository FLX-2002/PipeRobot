#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成顶面贴片装配位号图 + 位号清单。

数据来源（全部为仓库内已导出的制造/回读文件）：
  output/..._CPL.csv   位号、坐标、旋转、贴片/插件、封装
  output/..._BOM.csv   位号 -> 值/型号/立创编号
  output/PCB1_top.svg  顶面回读：每个焊盘的坐标/编号/网络（用于算 1 脚方向）
"""
import csv, math, os, re, collections
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, "装配图")
CPL = os.path.join(ROOT, "output", "PipeRobot_BLDC_3Motor_FOC_Driver_CPL.csv")
BOM = os.path.join(ROOT, "output", "PipeRobot_BLDC_3Motor_FOC_Driver_BOM.csv")
SVG = os.path.join(ROOT, "output", "PCB1_top.svg")

FONT_DIR = r"C:\Windows\Fonts"
F_CN = os.path.join(FONT_DIR, "msyh.ttc")
F_CN_B = os.path.join(FONT_DIR, "msyhbd.ttc")
F_EN = os.path.join(FONT_DIR, "arialbd.ttf")
F_EN_R = os.path.join(FONT_DIR, "arial.ttf")

BOARD_W, BOARD_H = 99.187, 70.104

# ---------- 颜色 ----------
PALETTE = {
    "U":  ((255, 214, 170), (176, 82, 0)),     # 芯片
    "Y":  ((255, 214, 235), (168, 0, 96)),     # 晶振
    "D":  ((222, 206, 255), (84, 38, 168)),    # 二极管 / LED
    "C":  ((204, 228, 255), (24, 86, 156)),    # 电容
    "R":  ((212, 240, 206), (36, 116, 44)),    # 电阻
    "X":  ((255, 236, 168), (146, 112, 0)),    # 其它 SMD (F1/L1/FB1/Q1/SW1)
    "J":  ((232, 232, 232), (90, 90, 90)),     # 插件
}


def cat(ref):
    if ref[0] == "J":
        return "J"
    if ref[0] in "UYDCR":
        return ref[0]
    return "X"


# ---------- 读数据 ----------
def load_cpl():
    rows = list(csv.DictReader(open(CPL, encoding="utf-16"), delimiter="\t"))
    out = {}
    for r in rows:
        out[r["Designator"]] = dict(
            x=float(r["Mid X"].replace("mm", "")),
            y=BOARD_H - float(r["Mid Y"].replace("mm", "")),   # CPL 的 Y 从下往上 -> 顶视 Y 从上往下
            rot=float(r["Rotation"]),
            smd=(r["SMD"].strip() == "Yes"),
            fp=r["Footprint"],
            val=r["Comment"],
        )
    return out


def load_bom():
    rows = list(csv.DictReader(open(BOM, encoding="utf-8-sig"), delimiter="\t"))
    out = {}
    for r in rows:
        for ref in r["Designator"].split(","):
            ref = ref.strip()
            if ref:
                out[ref] = dict(
                    qty=int(r["Quantity"]),
                    comment=r["Comment"],
                    fp=r["Footprint"],
                    mpn=r["Manufacturer Part"],
                    mfr=r["Manufacturer"],
                    lcsc=r["Supplier Part"],
                )
    return out


def _mm(X, Y):
    """SVG 回读坐标 -> 顶视 mm（与 CPL 转换后一致）。"""
    return ((X - 15.0) / 40.0, (2760.0 - Y) / 40.0)


def load_svg():
    """返回 outline 多边形、每个位号的焊盘列表。"""
    t = open(SVG, encoding="utf-8").read()
    m = re.search(r'<polygon data-kind="outline" points="([^"]+)"', t)
    outline = []
    for p in m.group(1).split():
        X, Y = p.split(",")
        outline.append(_mm(float(X), float(Y)))

    pads = collections.defaultdict(list)
    for g in re.findall(r'<g data-kind="pad".*?</g>', t, flags=re.S):
        ref = re.search(r'data-ref="([^"]+)"', g).group(1)
        num = re.search(r'data-pad-number="([^"]+)"', g).group(1)
        cx = float(re.search(r'data-x="([^"]+)"', g).group(1))
        cy = float(re.search(r'data-y="([^"]+)"', g).group(1))
        rot = float(re.search(r'data-rotation="([^"]+)"', g).group(1))
        tht = 'data-through-hole="true"' in g
        title = re.search(r"<title>(.*?)</title>", g).group(1)
        net = title.split("·", 1)[1].strip() if "·" in title else title.split()[-1]
        rc = re.search(r'<rect class="pad"([^>]*)/>', g)
        el = re.search(r'<ellipse class="pad"([^>]*)/>', g)
        if rc:
            a = dict(re.findall(r'([\w-]+)="([^"]*)"', rc.group(1)))
            x, y, w, h = float(a["x"]), float(a["y"]), float(a["width"]), float(a["height"])
            local = [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]
        else:
            a = dict(re.findall(r'([\w-]+)="([^"]*)"', el.group(1)))
            rx, ry = float(a.get("rx", a.get("cx", 0))), float(a.get("ry", a.get("cy", 0)))
            local = [(-rx, -ry), (rx, -ry), (rx, ry), (-rx, ry)]
            w, h = 2 * rx, 2 * ry
        c, s = math.cos(math.radians(rot)), math.sin(math.radians(rot))
        poly = []
        for lx, ly in local:
            X = cx + lx * c - ly * s
            Y = cy + lx * s + ly * c
            poly.append(_mm(X, Y))
        pads[ref].append(dict(num=num, net=net, poly=poly, tht=tht,
                              cx=_mm(cx, cy)[0], cy=_mm(cx, cy)[1]))
    return outline, pads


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


# ---------- 画图 ----------
FONT_CACHE = {}


def font(path, size):
    k = (path, size)
    if k not in FONT_CACHE:
        FONT_CACHE[k] = ImageFont.truetype(path, size)
    return FONT_CACHE[k]


def render(cpl, pads, outline, view, scale, out_path, title, subtitle, show_value=False):
    x0, y0, x1, y1 = view
    ML, MT, MR, MB = 36, 104, 36, 96
    W = int(ML + (x1 - x0) * scale + MR)
    H = int(MT + (y1 - y0) * scale + MB)
    img = Image.new("RGB", (W, H), (255, 255, 255))
    d = ImageDraw.Draw(img)

    def P(x, y):
        return (ML + (x - x0) * scale, MT + (y - y0) * scale)

    d.text((ML, 14), title, font=font(F_CN_B, 30), fill=(16, 40, 52))
    d.text((ML, 62), subtitle, font=font(F_CN, 17), fill=(64, 85, 97))

    # 板框
    d.polygon([P(*p) for p in outline], fill=(244, 249, 250))
    d.line([P(*p) for p in outline] + [P(*outline[0])], fill=(70, 96, 108), width=3)

    # 器件包络
    boxes = {}
    for ref, c in cpl.items():
        if ref not in pads:
            continue
        xs = [p[0] for q in pads[ref] for p in q["poly"]]
        ys = [p[1] for q in pads[ref] for p in q["poly"]]
        if not (x1 < min(xs) or x0 > max(xs) or y1 < min(ys) or y0 > max(ys)):
            padmm = max(0.16, 0.30 * (1.7 / scale) * 1.0)
            bx0, by0, bx1, by1 = min(xs) - 0.2, min(ys) - 0.2, max(xs) + 0.2, max(ys) + 0.2
            boxes[ref] = (bx0, by0, bx1, by1)

    for ref, (bx0, by0, bx1, by1) in boxes.items():
        fill, edge = PALETTE[cat(ref)]
        a = P(bx0, by0); b = P(bx1, by1)
        r = 3 if cpl[ref]["smd"] else 2
        d.rounded_rectangle([a[0], a[1], b[0], b[1]], radius=r, fill=fill, outline=edge,
                            width=2 if not cpl[ref]["smd"] else 1)

    # 焊盘
    for ref, plist in pads.items():
        for q in plist:
            pts = [P(*p) for p in q["poly"]]
            if q["tht"] and len(pts) == 4:
                xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
                d.ellipse([min(xs), min(ys), max(xs), max(ys)], fill=(216, 172, 92), outline=(140, 104, 44))
            else:
                d.polygon(pts, fill=(226, 184, 108), outline=(150, 116, 56))

    # 1 脚 / 极性端标记
    MARKED = ("U", "Y", "D", "Q", "J")
    for ref, plist in pads.items():
        if ref[0] in MARKED or ref in ("C24", "C101", "C201", "C301"):
            one = [q for q in plist if q["num"] == "1"]
            if one:
                px, py = P(one[0]["cx"], one[0]["cy"])
                rr = max(2.4, scale * 0.11)
                d.ellipse([px - rr, py - rr, px + rr, py + rr], fill=(214, 40, 40), outline=(140, 16, 16))

    # 位号（+值）
    for ref, (bx0, by0, bx1, by1) in boxes.items():
        a = P(bx0, by0); b = P(bx1, by1)
        cx, cy = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        w = b[0] - a[0]; h = b[1] - a[1]
        fs = max(9, int(scale * 0.50))
        if ref in ("U1",):
            fs = int(scale * 0.85)
        elif ref[0] == "U" and ref != "U1":
            fs = max(10, int(scale * 0.55))
        f1 = font(F_EN, fs)
        if show_value and cpl[ref]["smd"] and cpl[ref]["val"]:
            val = cpl[ref]["val"]
            if ref == "U1": val = "STM32F407ZGT6"
            f2 = font(F_EN_R, max(9, int(scale * 0.30)))
            d.text((cx, cy - fs * 0.52), ref, font=f1, fill=(18, 32, 40), anchor="mm",
                   stroke_width=2, stroke_fill=(255, 255, 255))
            d.text((cx, cy + fs * 0.62), val, font=f2, fill=(60, 70, 80), anchor="mm",
                   stroke_width=2, stroke_fill=(255, 255, 255))
        else:
            d.text((cx, cy), ref, font=f1, fill=(18, 32, 40), anchor="mm",
                   stroke_width=2, stroke_fill=(255, 255, 255))

    # 图例
    ly = H - MB + 22
    lx = ML
    legend = [("U", "芯片 U"), ("Y", "晶振 Y"), ("D", "二极管/LED D"),
              ("C", "电容 C"), ("R", "电阻 R"), ("X", "其它 SMD"), ("J", "插件(不贴片)")]
    for k, lab in legend:
        fill, edge = PALETTE[k]
        d.rectangle([lx, ly, lx + 22, ly + 20], fill=fill, outline=edge, width=2)
        d.text((lx + 30, ly + 1), lab, font=font(F_CN, 17), fill=(40, 60, 70))
        lx += 30 + int(d.textlength(lab, font=font(F_CN, 17))) + 26
    d.ellipse([lx + 4, ly + 2, lx + 18, ly + 16], fill=(214, 40, 40))
    d.text((lx + 26, ly + 1), "红点 = 1 脚 / 有极性端（阴极、+ 极）", font=font(F_CN, 17), fill=(40, 60, 70))
    d.text((ML, ly + 34), "贴片面：顶面 TOP（共 150 个 SMD）；顶视方向（与实物同向，丝印正读）",
           font=font(F_CN, 16), fill=(90, 105, 115))

    img.save(out_path, optimize=True)
    print("saved", out_path, img.size)


def main():
    cpl = load_cpl()
    bom = load_bom()
    outline, pads = load_svg()
    os.makedirs(OUT, exist_ok=True)

    n_smd = sum(1 for c in cpl.values() if c["smd"])
    n_tht = len(cpl) - n_smd
    sub = f"PipeRobot BLDC 3-Motor FOC Driver · 99.187 × 70.104 mm · {n_smd} 个 SMD + {n_tht} 个插件 · 顶视"

    render(cpl, pads, outline, (0, 0, BOARD_W, BOARD_H), 22,
           os.path.join(OUT, "01_全景_顶面贴片位号.png"),
           "① 全景：顶面贴片位号图", sub + " · 仅标位号")

    render(cpl, pads, outline, (0, 0, 61.0, BOARD_H), 34,
           os.path.join(OUT, "02_公共区_MCU_电源_通信.png"),
           "② 左半区：MCU / 电源 / 通信（公共区，无百位或 <100 的位号）",
           "含 C113~C115（Hall_A 滤波，属于电机 A 通道）；数值见位号清单", show_value=True)

    render(cpl, pads, outline, (60.5, 0, BOARD_W, 25.6), 46,
           os.path.join(OUT, "03_电机A_右上.png"),
           "③ 右上：电机 A 通道（位号 1xx，U5 = DRV8316C）",
           "1xx 位号全部属于电机 A；Hall_A 滤波电容 C113~C115 在板下沿中部（见 ②）", show_value=True)

    render(cpl, pads, outline, (60.5, 25.6, BOARD_W, 44.5), 46,
           os.path.join(OUT, "04_电机B_右中.png"),
           "④ 右中：电机 B 通道（位号 2xx，U6 = DRV8316C）",
           "2xx 位号全部属于电机 B；Hall_B 滤波电容 C213~C215 在板下沿中部（见 ②）", show_value=True)

    render(cpl, pads, outline, (60.5, 44.5, BOARD_W, BOARD_H), 46,
           os.path.join(OUT, "05_电机C_右下.png"),
           "⑤ 右下：电机 C 通道（位号 3xx，U7 = DRV8316C）",
           "3xx 位号全部属于电机 C；Hall_C 滤波电容 C313~C315 在板下沿中部（见 ②）", show_value=True)


if __name__ == "__main__":
    main()


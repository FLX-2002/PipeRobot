#!/usr/bin/env python3
"""Compare current EasyEDA schematic/PCB snapshot against the last approved baseline
and classify the required review tier: light | incremental | full.

Also supports --record-pass to save the approved baseline and update gate_state.json.
"""
import argparse
import hashlib
import json
import os
import re
import shutil
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

CRITICAL_NET_RE = re.compile(r"^(VM|VBUS|\+?5V|\+?3V3|VCC|VDD|VBAT|GND|AGND|PGND)", re.I)
CRITICAL_REF_RE = re.compile(r"^(H_|J_PWR|F\d+|D_TVS|U_MCU|U1$|STM32)", re.I)
MAX_INC_COMPS = 5
MAX_INC_NETS = 5
MAX_INC_LINES = 60
MAX_INC_VIAS = 20
BBOX_PAD_MIL = 200.0


def state_root() -> Path:
    env = os.environ.get("PLUGIN_DATA")
    if env:
        return Path(env)
    return Path(__file__).resolve().parent.parent / "state"


def safe_key(project: str) -> str:
    return re.sub(r"[^A-Za-z0-9._-]+", "_", project or "default")


def load_json(path: Path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def norm_sch(data):
    """Extract electrical mapping from `easyeda sch read` JSON."""
    res = data.get("result", data) if isinstance(data, dict) else {}
    comps = {}
    for c in res.get("components", []):
        ref = c.get("designator") or ""
        if not ref:
            continue
        dev = c.get("supplierId") or c.get("manufacturerId") or c.get("name") or ""
        pins = tuple(
            sorted(
                (str(p.get("number", p.get("pinNumber", ""))), str(p.get("net") or ""))
                for p in c.get("pads", c.get("pins", []))
            )
        )
        comps[ref] = (str(dev), pins)
    return comps


def diff_sch(base_data, cur_data):
    b_comps = norm_sch(base_data)
    c_comps = norm_sch(cur_data)
    changed_comps = sorted(
        {r for r in set(b_comps) | set(c_comps) if b_comps.get(r) != c_comps.get(r)}
    )
    changed_nets = set()
    for r in changed_comps:
        for side in (b_comps.get(r), c_comps.get(r)):
            if not side:
                continue
            for _, net in side[1]:
                if net:
                    changed_nets.add(net)
    changed_nets = sorted(changed_nets)
    reasons = []
    if not changed_comps:
        tier = "light"
        reasons.append("0 电气/引脚/型号变化（纯版面/文字/注解整理）")
    else:
        crit_refs = [r for r in changed_comps if CRITICAL_REF_RE.search(r)]
        crit_nets = [n for n in changed_nets if CRITICAL_NET_RE.search(n)]
        if len(changed_comps) > MAX_INC_COMPS:
            reasons.append(f"变动器件 {len(changed_comps)} > {MAX_INC_COMPS}")
        if len(changed_nets) > MAX_INC_NETS:
            reasons.append(f"变动网络 {len(changed_nets)} > {MAX_INC_NETS}")
        if crit_refs:
            reasons.append(f"涉及核心器件/接口: {', '.join(crit_refs[:6])}")
        if crit_nets:
            reasons.append(f"涉及电源/地轨: {', '.join(crit_nets[:6])}")
        tier = "full" if reasons else "incremental"
        if tier == "incremental":
            reasons.append(f"局部小改（{len(changed_comps)} 器件 / {len(changed_nets)} 网）")
    return {
        "kind": "sch",
        "tier": tier,
        "changed_components": changed_comps,
        "changed_nets": changed_nets,
        "affected_bbox_mil": None,
        "reasons": reasons,
    }


def _r(val, nd=1):
    return round(float(val or 0.0), nd)


def norm_pcb(data):
    comps = {}
    for c in data.get("components", []):
        ref = c.get("designator") or ""
        if not ref:
            continue
        dev = c.get("name") or ""
        if isinstance(c.get("device"), dict):
            dev = c["device"].get("name") or dev
        pads = tuple(
            sorted(
                (
                    str(p.get("padNumber", p.get("number", ""))),
                    str(p.get("net") or ""),
                    _r(p.get("x")),
                    _r(p.get("y")),
                    _r(p.get("width")),
                    _r(p.get("height")),
                    int(p.get("layer", 12)),
                    str(p.get("hole") or ""),
                )
                for p in c.get("pads", [])
            )
        )
        comps[ref] = (
            _r(c.get("x")),
            _r(c.get("y")),
            _r(c.get("rotation")),
            int(c.get("layer", 1)),
            str(dev),
            pads,
        )

    copper = data.get("copper", {})
    lines = Counter()
    for l in copper.get("lines", []):
        p1 = (_r(l.get("startX")), _r(l.get("startY")))
        p2 = (_r(l.get("endX")), _r(l.get("endY")))
        if p1 > p2:
            p1, p2 = p2, p1
        lines[(str(l.get("net") or ""), int(l.get("layer", 1)), _r(l.get("lineWidth"), 2), p1, p2)] += 1

    vias = Counter()
    for v in copper.get("vias", []):
        vias[(str(v.get("net") or ""), _r(v.get("x")), _r(v.get("y")), _r(v.get("diameter")), _r(v.get("holeDiameter")))] += 1

    pours = Counter()
    for po in copper.get("pours", []):
        pours[(str(po.get("net") or ""), int(po.get("layer", 1)), str(po.get("bbox") or ""))] += 1

    return comps, lines, vias, pours


def _expand_bbox(bbox, x, y):
    if bbox is None:
        return [x, y, x, y]
    return [min(bbox[0], x), min(bbox[1], y), max(bbox[2], x), max(bbox[3], y)]


def diff_pcb(base_data, cur_data):
    b_c, b_l, b_v, b_p = norm_pcb(base_data)
    c_c, c_l, c_v, c_p = norm_pcb(cur_data)

    changed_comps = sorted({r for r in set(b_c) | set(c_c) if b_c.get(r) != c_c.get(r)})
    changed_nets = set()
    bbox = None

    for r in changed_comps:
        for side in (b_c.get(r), c_c.get(r)):
            if not side:
                continue
            bbox = _expand_bbox(bbox, side[0], side[1])
            for pad in side[5]:
                if pad[1]:
                    changed_nets.add(pad[1])
                bbox = _expand_bbox(bbox, pad[2], pad[3])

    dl = (c_l - b_l) + (b_l - c_l)
    dv = (c_v - b_v) + (b_v - c_v)
    dp = (c_p - b_p) + (b_p - c_p)

    changed_lines_cnt = sum(dl.values())
    changed_vias_cnt = sum(dv.values())
    changed_pours_cnt = sum(dp.values())

    for (net, _layer, _w, p1, p2), _cnt in dl.items():
        if net:
            changed_nets.add(net)
        bbox = _expand_bbox(bbox, p1[0], p1[1])
        bbox = _expand_bbox(bbox, p2[0], p2[1])
    for (net, x, y, _d, _h), _cnt in dv.items():
        if net:
            changed_nets.add(net)
        bbox = _expand_bbox(bbox, x, y)
    for (net, _layer, _bb), _cnt in dp.items():
        if net:
            changed_nets.add(net)

    changed_nets = sorted(changed_nets)
    padded_bbox = (
        [
            round(bbox[0] - BBOX_PAD_MIL, 1),
            round(bbox[1] - BBOX_PAD_MIL, 1),
            round(bbox[2] + BBOX_PAD_MIL, 1),
            round(bbox[3] + BBOX_PAD_MIL, 1),
        ]
        if bbox is not None
        else None
    )

    reasons = []
    if not changed_comps and changed_lines_cnt == 0 and changed_vias_cnt == 0 and changed_pours_cnt == 0:
        tier = "light"
        reasons.append("0 器件/焊盘/走线/过孔/铺铜变化（纯丝印/注解/3D 调整）")
    else:
        crit_refs = [r for r in changed_comps if CRITICAL_REF_RE.search(r)]
        if len(changed_comps) > MAX_INC_COMPS:
            reasons.append(f"变动器件 {len(changed_comps)} > {MAX_INC_COMPS}")
        if len(changed_nets) > MAX_INC_NETS:
            reasons.append(f"变动网络 {len(changed_nets)} > {MAX_INC_NETS}")
        if changed_lines_cnt > MAX_INC_LINES:
            reasons.append(f"变动走线段 {changed_lines_cnt} > {MAX_INC_LINES}")
        if changed_vias_cnt > MAX_INC_VIAS:
            reasons.append(f"变动过孔 {changed_vias_cnt} > {MAX_INC_VIAS}")
        if changed_pours_cnt > 0:
            reasons.append(f"铜皮铺铜变动 {changed_pours_cnt} 处")
        if crit_refs:
            reasons.append(f"涉及核心器件/接口: {', '.join(crit_refs[:6])}")
        tier = "full" if reasons else "incremental"
        if tier == "incremental":
            reasons.append(
                f"局部小改（{len(changed_comps)} 器件 / {len(changed_nets)} 网 / {changed_lines_cnt} 线段 / {changed_vias_cnt} 过孔）"
            )

    return {
        "kind": "pcb",
        "tier": tier,
        "changed_components": changed_comps,
        "changed_nets": changed_nets,
        "changed_lines": changed_lines_cnt,
        "changed_vias": changed_vias_cnt,
        "changed_pours": changed_pours_cnt,
        "affected_bbox_mil": padded_bbox,
        "reasons": reasons,
    }


def main():
    ap = argparse.ArgumentParser(description="Incremental PCB/SCH review diff & gate recorder")
    ap.add_argument("--kind", choices=["sch", "pcb"], required=True)
    ap.add_argument("--project", default="default")
    ap.add_argument("--current", required=True, help="Path to fresh sch read / pcb dump JSON")
    ap.add_argument("--baseline", help="Optional explicit baseline JSON path")
    ap.add_argument("--state-dir", help="Optional override for plugin state directory")
    ap.add_argument("--record-pass", action="store_true", help="Save current snapshot as baseline and mark gate passed")
    ap.add_argument("--tier", choices=["light", "incremental", "full"], default="full")
    args = ap.parse_args()

    sdir = Path(args.state_dir) if args.state_dir else state_root()
    pkey = safe_key(args.project)
    pdir = sdir / pkey
    base_path = Path(args.baseline) if args.baseline else (pdir / f"baseline_{args.kind}.json")
    cur_path = Path(args.current)
    gate_file = sdir / "gate_state.json"

    if not cur_path.is_file():
        print(json.dumps({"error": f"current file not found: {cur_path}"}, ensure_ascii=False))
        sys.exit(2)

    if args.record_pass:
        pdir.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(cur_path, base_path)
        gate_data = {}
        if gate_file.is_file():
            try:
                gate_data = load_json(gate_file)
            except Exception:
                gate_data = {}
        gate_data.setdefault(pkey, {})[args.kind] = {
            "passed": True,
            "tier": args.tier,
            "at": datetime.now(timezone.utc).isoformat(),
            "baseline": str(base_path),
            "sha256": sha256_file(cur_path),
        }
        gate_file.write_text(json.dumps(gate_data, ensure_ascii=False, indent=2), encoding="utf-8")
        print(
            json.dumps(
                {
                    "recorded": True,
                    "project": pkey,
                    "kind": args.kind,
                    "tier": args.tier,
                    "baseline": str(base_path),
                    "gate_state": str(gate_file),
                },
                ensure_ascii=False,
                indent=2,
            )
        )
        return

    if not base_path.is_file():
        print(
            json.dumps(
                {
                    "kind": args.kind,
                    "project": pkey,
                    "baseline_exists": False,
                    "tier": "full",
                    "reasons": ["未找到上次审查通过的基线快照，必须执行首次全量 3 轮审查"],
                    "baseline": str(base_path),
                },
                ensure_ascii=False,
                indent=2,
            )
        )
        return

    base_data = load_json(base_path)
    cur_data = load_json(cur_path)
    result = diff_sch(base_data, cur_data) if args.kind == "sch" else diff_pcb(base_data, cur_data)
    result["project"] = pkey
    result["baseline_exists"] = True
    result["baseline"] = str(base_path)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

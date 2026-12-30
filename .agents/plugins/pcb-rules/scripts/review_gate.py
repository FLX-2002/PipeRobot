#!/usr/bin/env python3
"""PreToolUse hook for EasyEDA milestone review gates.

- Blocks `easyeda pcb import-changes` unless Gate A (sch) is recorded as passed.
- Blocks `easyeda pcb export-gerber` unless Gate B (pcb) is recorded as passed.
- Respects explicit bypass via `EASYEDA_SKIP_GATE=1` (in env or command prefix).
- Fails open (`{}`) for all unrelated commands or unexpected parse errors.
"""
import json
import os
import re
import sys
from pathlib import Path

CMD_SPLIT_RE = re.compile(r"(?:&&|\|\||;|\r?\n)+")
GATE_CMD_RE = re.compile(
    r"""^\s*(?:&\s*)?['"]?(?:[^'"\r\n]*[\\/])?easyeda(?:\.exe)?['"]?\s+pcb\s+(import-changes|export-gerber)\b""",
    re.I,
)
HELP_RE = re.compile(r"(?:^|\s)(?:--help|-h)(?:\s|$)")
PROJECT_RE = re.compile(r"""--project(?:=|\s+)['"]?([A-Za-z0-9._-]+)['"]?""")
BYPASS_RE = re.compile(r"""(?:\$env:)?EASYEDA_SKIP_GATE\s*=\s*['"]?1['"]?""", re.I)


def state_root() -> Path:
    env = os.environ.get("PLUGIN_DATA")
    if env:
        return Path(env)
    return Path(__file__).resolve().parent.parent / "state"


def safe_key(project: str) -> str:
    return re.sub(r"[^A-Za-z0-9._-]+", "_", project or "default")


def emit(obj):
    sys.stdout.write(json.dumps(obj, ensure_ascii=False))
    sys.stdout.flush()


def main():
    try:
        raw = sys.stdin.read()
        if not raw.strip():
            emit({})
            return
        payload = json.loads(raw)
    except Exception:
        emit({})
        return

    tool_call = payload.get("toolCall") or {}
    if tool_call.get("name") != "run_command":
        emit({})
        return

    args = tool_call.get("args") or {}
    cmdline = str(args.get("CommandLine") or "")
    if not cmdline or ("import-changes" not in cmdline and "export-gerber" not in cmdline):
        emit({})
        return

    if os.environ.get("EASYEDA_SKIP_GATE") == "1" or BYPASS_RE.search(cmdline):
        emit({})
        return

    matched_subcmd = None
    matched_seg = ""
    for seg in CMD_SPLIT_RE.split(cmdline):
        m = GATE_CMD_RE.search(seg)
        if m:
            if HELP_RE.search(seg):
                continue
            matched_subcmd = m.group(1).lower()
            matched_seg = seg
            break

    if not matched_subcmd:
        emit({})
        return

    gate_kind = "sch" if matched_subcmd == "import-changes" else "pcb"
    gate_label = "门禁 A（原理图）" if gate_kind == "sch" else "门禁 B（PCB）"

    pm = PROJECT_RE.search(matched_seg) or PROJECT_RE.search(cmdline)
    pkey = safe_key(pm.group(1) if pm else "default")

    state_file = state_root() / "gate_state.json"
    passed = False
    if state_file.is_file():
        try:
            data = json.loads(state_file.read_text(encoding="utf-8-sig"))
            rec = (data.get(pkey) or {}).get(gate_kind) or {}
            passed = bool(rec.get("passed"))
        except Exception:
            passed = False

    if passed:
        emit({})
        return

    script = Path(__file__).resolve().parent / "diff_baseline.py"
    reason = (
        f"[pcb-rules 拦截] 执行 `easyeda pcb {matched_subcmd}` 前尚未通过 {gate_label}（project={pkey}）。\n"
        f"请先激活 `pcb-pre-production-review` Skill：\n"
        f"1) 导出新鲜快照并运行 `python \"{script}\" --kind {gate_kind} --project {pkey} --current <fresh.json>` 自动判档（🟢light / 🟡incremental / 🔴full）；\n"
        f"2) 按档位完成检查（若本次是纯整理排版先跑 `schematic-tidy` 确认网表差异=0）；\n"
        f"3) 通过后运行 `--record-pass --kind {gate_kind} --project {pkey} --tier <tier> --current <fresh.json>` 登记放行，再重试本命令。\n"
        f"（如用户明确要求跳过审查，可加 `EASYEDA_SKIP_GATE=1`。）"
    )
    emit({"decision": "deny", "reason": reason})


if __name__ == "__main__":
    main()

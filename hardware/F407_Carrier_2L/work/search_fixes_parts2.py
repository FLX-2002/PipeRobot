import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1] if len(sys.argv) > 1 else "5b26d082-257f-4603-a8a3-8dc1137dd85e"
LIB_SYS = "0819f05c4eef4c71ace90d822a990e87"

QUERIES = [
    ("c1n_fh", "0805B102K500NT"),
    ("c1n_sam", "CL21B102KBANNNC"),
    ("c1n_yag", "CC0805KRX7R9BB102"),
    ("c1n_lcsc", "C49679"),
    ("c22n_sam", "CL21B223KBANNNC"),
    ("c22n_fh", "0805B223K500NT"),
    ("c22n_lcsc", "C1729"),
    ("c470_1", "50V470UF"),
    ("c470_2", "50V470uF"),
    ("c470_3", "470uF/50V"),
    ("c470_4", "EWH1HM471"),
    ("c470_5", "UVR1H471"),
    ("c470_6", "KMG50VB471"),
]

out = {}
for k, q in QUERIES:
    cmd = [EXE, "lib", "search", "--window", WIN, "--library", LIB_SYS, "--limit", "5", "--query", q]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    data = json.loads(res.stdout) if res.returncode == 0 else {"err": res.stderr}
    r = data.get("result", data)
    comps = r.get("components", [])
    out[k] = comps
    print(f"=== {k} ({q}): {len(comps)} ===")
    for it in comps[:3]:
        print(" ", it.get("uuid"), "|", it.get("lcsc"), "|", it.get("manufacturerId"), "|", it.get("footprintName"), "|", it.get("description", "")[:60])

with open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\parts_fixes_search2.json", "w", encoding="utf-8") as f:
    json.dump(out, f, ensure_ascii=False, indent=2)

import json
import os
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1] if len(sys.argv) > 1 else "5b26d082-257f-4603-a8a3-8dc1137dd85e"
LIB_SYS = "0819f05c4eef4c71ace90d822a990e87"
OUT_PATH = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\parts_fixes_search_raw.json"

QUERIES = {
    "tvs_smbj24a": "SMBJ24A",
    "cap_470u_50v": "470uF 50V",
    "cap_1n_0805": "1nF 50V 0805",
    "cap_22n_0805": "22nF 50V 0805",
    "fiducial_check": "FIDUCIAL",
}


def search_one(q):
    cmd = [EXE, "lib", "search", "--window", WIN, "--library", LIB_SYS, "--limit", "8", "--query", q]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if res.returncode != 0:
        return {"error": res.stderr.strip(), "stdout": res.stdout.strip()}
    try:
        data = json.loads(res.stdout)
        return data.get("result", data)
    except Exception as e:
        return {"parse_error": str(e), "raw": res.stdout[:400]}


def main():
    out = {}
    for key, q in QUERIES.items():
        r = search_one(q)
        out[key] = r
        items = r.get("devices") or r.get("items") or r.get("results") or []
        print(f"=== {key} ({q}): {len(items)} hits ===")
        for it in items[:8]:
            fp = (it.get("footprint") or {}).get("name") if isinstance(it.get("footprint"), dict) else it.get("footprint")
            print(
                " ",
                it.get("uuid"),
                "| LCSC:",
                it.get("supplierPart") or it.get("lcsc") or it.get("code"),
                "| MPN:",
                it.get("manufacturerPart") or it.get("mpn") or it.get("name"),
                "| FP:",
                fp,
                "| Title:",
                it.get("title") or it.get("name"),
            )
    with open(OUT_PATH, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=2)


if __name__ == "__main__":
    main()

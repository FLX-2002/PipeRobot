import json
import os
import subprocess

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = "2a16fe31-00e9-4894-8974-cd465f302c40"
LIB_SYS = "0819f05c4eef4c71ace90d822a990e87"
OUT_PATH = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\parts_search_raw.json"

QUERIES = {
    "buck_sct2430": "SCT2430STER",
    "buck_sct2432": "SCT2432STER",
    "buck_lmr14030": "LMR14030SDDAR",
    "ind_15u_8040": "SWPA8040S150MT",
    "ind_22u_8040": "SWPA8040S220MT",
    "ind_22u_smd": "22uH 8040",
    "cap_10u_50v_1206": "10uF 50V 1206",
    "cap_22u_25v_1206": "22uF 25V 1206",
    "cap_100n_50v_0805": "100nF 50V 0805",
    "res_100k_0805": "100k 0805 1%",
    "res_10k_0805": "10k 0805 1%",
    "res_52k3_0805": "52.3k 0805",
    "res_51k_0805": "51k 0805 1%",
    "diode_ss34": "SS34",
    "ic_am26lv32": "AM26LV32",
    "hdr_box_2x5": "DC3-10P",
    "hdr_box_2x5_alt": "2x5P 2.54mm 牛角",
    "ic_sn65hvd230": "SN65HVD230DR",
    "ic_sit65hvd230": "SIT65HVD230DR",
}


def search_one(q):
    cmd = [EXE, "lib", "search", "--window", WIN, "--library", LIB_SYS, "--limit", "5", "--query", q]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if res.returncode != 0:
        return {"error": res.stderr.strip(), "stdout": res.stdout.strip()}
    try:
        data = json.loads(res.stdout)
        return data.get("result", data)
    except Exception as e:
        return {"parse_error": str(e), "raw": res.stdout[:400]}


def main():
    os.makedirs(os.path.dirname(OUT_PATH), exist_ok=True)
    out = {}
    for key, q in QUERIES.items():
        r = search_one(q)
        out[key] = r
        items = r.get("devices") or r.get("items") or r.get("results") or []
        print(f"=== {key} ({q}): {len(items)} hits ===")
        for it in items[:4]:
            print(
                " ",
                it.get("uuid"),
                "| LCSC:",
                it.get("supplierPart") or it.get("lcsc") or it.get("code"),
                "| MPN:",
                it.get("manufacturerPart") or it.get("mpn") or it.get("name"),
                "| FP:",
                (it.get("footprint") or {}).get("name") if isinstance(it.get("footprint"), dict) else it.get("footprint"),
                "| Title:",
                it.get("title") or it.get("name"),
            )
    with open(OUT_PATH, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=2)
    print("Saved:", OUT_PATH)


if __name__ == "__main__":
    main()

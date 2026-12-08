import json
import sys

def inspect(log_path, chk_path=None, save_drc=None):
    with open(log_path, encoding="utf-8-sig") as f:
        txt = f.read()
    pos = txt.rfind('"violations"')
    obj = None
    if pos >= 0:
        start = txt.rfind("{", 0, pos)
        depth = 0
        end = start
        in_str = False
        esc = False
        for i in range(start, len(txt)):
            ch = txt[i]
            if in_str:
                if esc:
                    esc = False
                elif ch == "\\":
                    esc = True
                elif ch == '"':
                    in_str = False
            else:
                if ch == '"':
                    in_str = True
                elif ch == "{":
                    depth += 1
                elif ch == "}":
                    depth -= 1
                    if depth == 0:
                        end = i + 1
                        break
        obj = json.loads(txt[start:end])
        if save_drc:
            with open(save_drc, "w", encoding="utf-8") as df:
                json.dump(obj, df, indent=2)
        print(f"DRC passed={obj.get('passed')}, total={obj.get('total')}")
        for cat in obj.get("violations", []):
            print(f"=== {cat.get('name')} {cat.get('title')} ===")
            if cat.get("name") == "Connection Error":
                for sub in cat.get("list", []):
                    objs = [r.get("obj1", {}).get("suffix") for r in sub.get("list", [])]
                    print(f"  UNROUTED {sub.get('name')} ({sub.get('count')}): {objs[:12]}")
                continue
            for sub in cat.get("list", []):
                for row in sub.get("list", []):
                    ed = row.get("explanation", {}).get("errData", {})
                    print(" ", sub.get("name"), "|", row.get("errorObjType"), "|",
                          row.get("obj1", {}).get("suffix"), "vs", row.get("obj2", {}).get("suffix"),
                          "| L=", ed.get("layerIds"), "| pos=", ed.get("position"), "| objs=", row.get("objs"))

    if chk_path:
        c = json.load(open(chk_path, encoding="utf-8-sig"))
        print("\n=== PCB CHECK SUMMARY ===")
        print(c.get("summary"))
        by_type = {}
        for x in c.get("findings", []):
            by_type.setdefault(x.get("type"), []).append(x)
        for t in ("clearance", "overlapping-vias", "dangling-end", "track-over-pad", "duplicate-segment", "single-layer-via"):
            items = by_type.get(t, [])
            print(f"  {t}: {len(items)} -> samples: {items[:3]}")

if __name__ == "__main__":
    inspect(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None, sys.argv[3] if len(sys.argv) > 3 else None)

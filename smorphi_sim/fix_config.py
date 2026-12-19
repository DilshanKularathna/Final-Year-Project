import json

for f in ["configs/development_sweep.json", "configs/final_sweep.json"]:
    c = json.load(open(f, encoding="utf-8-sig"))
    s = c["settings"]
    n = 0
    for x in s:
        if (x.get("method") == "proposed" and x.get("trigger") == "fuzzy"
                and x.get("space") == "activity" and x.get("crossing") == "binary"):
            x["crossing"] = "avoidable"
            n += 1
    if n == 2:
        for b in ("none", "soft"):
            s.append({"method": "proposed", "trigger": "fuzzy",
                      "space": "activity", "budget": b, "crossing": "binary"})
        json.dump(c, open(f, "w", encoding="utf-8"), indent=4)
    print(f, "converted:", n, "settings now:", len(s))
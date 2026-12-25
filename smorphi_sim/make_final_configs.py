import json, os

def arm(method, trigger, space, budget, iv, w3=5):
    d = {"method": method, "trigger": trigger, "space": space, "budget": budget, "request_interval": iv}
    if method == "proposed":
        d["crossing"] = "binary"
        d["w3"] = w3
    return d

base = {"duration": 180, "seeds": "101-200", "workers": 4, "scenarios": ["busy"],
        "grid": {"w1": [1], "w2": [0.5], "w3": [5], "k": [1], "lambda": [5],
                 "theta_r": [0.6], "crossing": ["binary"]}}

def write(name, settings):
    cfg = dict(base, settings=settings, output_csv=f"results/{name}.csv")
    os.makedirs("configs", exist_ok=True)
    json.dump(cfg, open(f"configs/{name}.json", "w"), indent=2)
    print(name, len(settings), "settings")

A, B = [], []
for trig, lst in (("rule", A), ("fuzzy", B)):
    for m in ("nearest", "motion", "proposed"):
        for sp in ("fixed", "activity"):
            for bud in ("none", "soft"):
                lst.append(arm(m, trig, sp, bud, 40))
    lst.append(arm("proposed", trig, "activity", "soft", 40, w3=0))

C = []
for trig in ("rule", "fuzzy"):
    for m in ("nearest", "proposed"):
        for bud in ("none", "soft"):
            C.append(arm(m, trig, "activity", bud, 10))
    C.append(arm("proposed", trig, "activity", "soft", 10, w3=0))
for bud in ("none", "soft"):
    C.append(arm("motion", "rule", "activity", bud, 10))

write("final_A", A)
write("final_B", B)
write("final_C", C)
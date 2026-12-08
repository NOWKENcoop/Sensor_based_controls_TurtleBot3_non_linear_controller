import csv, sys
for p in sys.argv[1:]:
    L = list(csv.DictReader(open(p)))
    t0 = float(L[0]["t"]); on = []
    for r in L:
        d = float(r["w_sent"]) - float(r["w_cmd"])
        on.append((float(r["t"]) - t0, d > 0.5))
    iv, a = [], None
    for t, f in on:
        if f and a is None: a = t
        if not f and a is not None: iv.append((a, t)); a = None
    if a is not None: iv.append((a, on[-1][0]))
    print(p.split("/")[-1], "->", ", ".join(f"{x:.1f}-{y:.1f} s" for x, y in iv) or "aucun choc", "| etats :", sorted({r["state"] for r in L}))

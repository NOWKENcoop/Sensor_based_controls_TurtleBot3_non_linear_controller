#!/usr/bin/env python3
"""
Analyse un log de tracking_node SANS numpy ni matplotlib (Python standard seulement),
donc utilisable sur l'hote.   python3 analyse_log.py log_hybrid.csv [log_article.csv ...]
"""
import csv, math, sys


def stats(v):
    v = [x for x in v if not math.isnan(x)]
    if not v:
        return float("nan"), float("nan"), float("nan")
    return sum(v) / len(v), math.sqrt(sum(x * x for x in v) / len(v)), max(v)


def analyse(path):
    rows = list(csv.DictReader(open(path)))
    if len(rows) < 10:
        print(f"{path} : log vide ou trop court ({len(rows)} lignes)"); return
    f = lambda k: [float(r[k]) for r in rows]
    t = f("t"); t0 = t[0]; t = [x - t0 for x in t]
    st = [r["state"] for r in rows]
    x, y = f("x"), f("y")
    xe, ye, phie = f("xe"), f("ye"), f("phie")
    v, w = f("v_cmd"), f("w_cmd")
    print(f"\n===== {path} =====")
    print(f"{len(rows)} lignes, duree {t[-1]:.1f} s (temps simule)")
    # duree par etat
    dur = {}
    for i in range(1, len(t)):
        dur[st[i]] = dur.get(st[i], 0.0) + (t[i] - t[i - 1])
    print("duree par etat :", ", ".join(f"{k} {d:.1f}s" for k, d in dur.items()))
    trk = [i for i, s in enumerate(st) if s == "TRACK"]
    app = [i for i, s in enumerate(st) if s != "TRACK"]
    if app:
        j = max(app)
        path = sum(math.hypot(x[i + 1] - x[i], y[i + 1] - y[i]) for i in range(j))
        print(f"approche : {t[j]:.1f} s, trajet {path:.2f} m, "
              f"distance en ligne droite depart->engagement {math.hypot(x[j]-x[0], y[j]-y[0]):.2f} m")
    if trk:
        i0 = trk[0]
        e = [math.hypot(xe[i], ye[i]) for i in trk]
        m, r, mx = stats(e)
        print(f"engagement a t = {t[i0]:.1f} s ; erreur de position pendant TRACK : "
              f"moyenne {m*1000:.0f} mm, rms {r*1000:.0f} mm, max {mx*1000:.0f} mm, finale {e[-1]*1000:.0f} mm")
        mp = stats([abs(phie[i]) for i in trk])
        print(f"erreur de cap pendant TRACK : moyenne {math.degrees(mp[0]):.1f} deg, max {math.degrees(mp[2]):.1f} deg")
        late = [e[k] for k, i in enumerate(trk) if t[i] > t[i0] + 10]
        if late:
            print(f"erreur apres 10 s de suivi : moyenne {sum(late)/len(late)*1000:.0f} mm, max {max(late)*1000:.0f} mm")
    nrev = sum(1 for a in v if a < -0.005)
    print(f"v_cmd : min {min(v):.3f}, max {max(v):.3f} m/s ; marche arriere sur {nrev} pas"
          f" ({'OUI' if nrev else 'non'})")
    print(f"w_cmd : min {min(w):.2f}, max {max(w):.2f} rad/s")
    dv = [abs(v[i + 1] - v[i]) for i in range(len(v) - 1)]
    print(f"variation moyenne de v_cmd par pas : {sum(dv)/len(dv):.4f} m/s")


for p in (sys.argv[1:] or ["tracking_log.csv"]):
    analyse(p)

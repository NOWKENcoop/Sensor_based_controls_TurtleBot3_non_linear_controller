#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
temps_rattrapage.py - TEMPS MIS PAR LE ROBOT A REJOINDRE LA TRAJECTOIRE quand il part eloigne (cas loin10 ; aussi loin10_chocs, loin10_pousse,
loin10_souffle : le debut de l'essai est le meme rattrapage).

Pour chaque essai : distance initiale a la reference (mm), temps tc apres lequel l'ecart de position reste sous 10 mm pendant 1 s (meme
definition que la figure "depart" de figures_presentation.py), plus grand ecart avant tc (mm). Puis la moyenne par forme et par configuration.

Usage (depuis ~/projet_fntsm/src/tb3_fntsm/scripts ; source ~/projet_fntsm/env.sh)
  python3 temps_rattrapage.py v2_cercle v2_huit
  python3 temps_rattrapage.py v2_cercle v2_huit --cas loin10 loin10_chocs loin10_pousse loin10_souffle --csv rattrapage_v2.csv
"""
import argparse
import csv
import glob
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import figures_presentation as FP  # noqa: E402

ORDRE = ["sans", "fntsm", "fntsm_dob"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dossiers", nargs="+")
    ap.add_argument("--cas", nargs="+", default=["loin10", "loin10_chocs", "loin10_pousse", "loin10_souffle"])
    ap.add_argument("--csv", help="ecrire les lignes dans ce fichier")
    a = ap.parse_args()
    lignes = []
    print(f"{'dossier':<10} {'essai':<34} {'depart (mm)':>11} {'rattrapage tc (s)':>18} {'ecart max avant tc (mm)':>24}")
    for dos in a.dossiers:
        forme = os.path.basename(os.path.normpath(dos))
        for cas in a.cas:
            for p in sorted(glob.glob(os.path.join(dos, f"{cas}__*__*.csv"))):
                nom = os.path.basename(p)
                cfg = nom.split("__")[1]
                try:
                    r = FP.charger(p, "loin10")["r"]      # meme analyse pour tous les cas : on ne regarde que le debut de l'essai
                except Exception as e:                      # noqa: BLE001
                    print(f"!! {nom} ignore : {type(e).__name__}: {e}")
                    continue
                e0 = float(np.hypot(r["e0"][0], r["e0"][1]))
                tc = r["tc"]
                lignes.append(dict(dossier=dos, cas=cas, config=cfg, fichier=nom, depart_mm=round(e0, 1),
                                   tc_s=None if tc is None else round(float(tc), 2), pic_mm=round(float(r["pic"]), 1)))
                print(f"{dos:<10} {nom:<34} {e0:11.0f} {('jamais' if tc is None else f'{tc:.1f}'):>18} {r['pic']:24.0f}")
    print("\nMOYENNE par dossier et configuration (tous cas confondus : meme rattrapage au debut de chaque essai)")
    print(f"{'dossier':<10} {'config':<10} {'n':>3} {'depart (mm)':>12} {'tc moyen (s)':>13} {'tc min':>7} {'tc max':>7}")
    for dos in a.dossiers:
        for cfg in ORDRE:
            L = [l for l in lignes if l["dossier"] == dos and l["config"] == cfg]
            tcs = [l["tc_s"] for l in L if l["tc_s"] is not None]
            if not L:
                continue
            print(f"{dos:<10} {cfg:<10} {len(L):>3} {np.mean([l['depart_mm'] for l in L]):12.0f} "
                  f"{(np.mean(tcs) if tcs else float('nan')):13.2f} {(min(tcs) if tcs else float('nan')):7.2f} {(max(tcs) if tcs else float('nan')):7.2f}"
                  + ("" if len(tcs) == len(L) else f"   ({len(L) - len(tcs)} essai(s) sans rattrapage)"))
    if a.csv and lignes:
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(lignes[0].keys()))
            w.writeheader()
            w.writerows(lignes)
        print("fichier :", a.csv)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
tableau_clips.py - met a jour dans le README les blocs de videos du second protocole, A PARTIR DES FICHIERS QUI EXISTENT VRAIMENT
(un lien vers un fichier absent n'est jamais ecrit : la cellule dit "phone pending" ou "RViz pending").

Deux blocs du README, delimites par des marqueurs HTML (invisibles sur GitHub) :
  <!-- gifs-v2:begin --> ... <!-- gifs-v2:end -->    apercus animes (GIF) : une sous-partie par cas, telephone et RViz
  <!-- clips-v2:begin --> ... <!-- clips-v2:end -->  tableau de tous les clips (24 cas x 3 configurations)

Noms attendus (produits par decouper_videos.py et clips_to_gifs.py pour le bloc d'essais filme, ici 02) :
  docs/videos/video_<forme>_x2_<cas>_<config>_<bloc>.mp4         telephone
  docs/videos/rviz/video_<forme>_x2_<cas>_<config>_<bloc>.mp4    ecran RViz
  docs/gifs/<forme>_x2_<cas>_<config>_<bloc>_phone.gif / _rviz.gif

Usage (depuis ~/projet_fntsm/src) :
  python3 tb3_fntsm/scripts/tableau_clips.py --readme README.md
  python3 tb3_fntsm/scripts/tableau_clips.py --readme README.md --bloc 2 --dry     # affiche sans ecrire
"""
import argparse
import os
import re
import sys

FORMES = [("cercle", "Circle"), ("huit", "Figure-eight")]
CAS = [("loin10", "start offset"), ("loin10_chocs", "start offset and shocks"),
       ("loin10_pousse", "start offset and pushes"), ("loin10_souffle", "start offset and blower")]
CFG = [("sans", "No inner loop"), ("fntsm", "FNTSM"), ("fntsm_dob", "FNTSM and observer")]
# apercus animes a montrer (forme, cas, phrase de description)
GIFS = [
    ("cercle", "loin10", "**Circle, start away from the path, no disturbance.** The robot starts 14 cm from the blue band and joins it."),
    ("cercle", "loin10_chocs", "**Circle, start away from the path, repeated shocks.** After it has joined the path, the robot receives a shock of +1.0 rad/s for 1 s every 4 s from 12 s."),
    ("huit", "loin10", "**Figure-eight, start away from the path, no disturbance.** The robot starts 14 cm from the blue band and joins it."),
    ("huit", "loin10_chocs", "**Figure-eight, start away from the path, repeated shocks.** The shocks start at 12 s, so the robot receives 13 of them during the pass."),
    ("huit", "loin10_pousse", "**Figure-eight, start away from the path, foot pushes.** The operator pushes the robot with the foot at free instants, from 12 s to 4 s before the end."),
]
GIF_CFG = [("sans", "Without inner loop"), ("fntsm_dob", "FNTSM and observer")]

# Clips TELEPHONE du bloc 2 dont une partie de l'essai est hors du film (plan de decouper_videos.py du 10 decembre, au dela de 2 s) :
# (forme, cas, config) -> (secondes manquantes au debut, secondes manquantes a la fin)
PHONE_MANQUE = {
    ("huit", "loin10", "fntsm"): (15, 0),
    ("huit", "loin10", "fntsm_dob"): (16, 0),
    ("huit", "loin10_chocs", "fntsm"): (0, 3),
    ("huit", "loin10_chocs", "fntsm_dob"): (15, 0),
    ("huit", "loin10_pousse", "sans"): (0, 12),
    ("huit", "loin10_pousse", "fntsm"): (0, 7),
    ("huit", "loin10_souffle", "sans"): (0, 5),
}
SEUIL_GIF = 5      # un apercu anime de film TELEPHONE auquel il manque au moins 5 s au DEBUT n'est pas montre : il ne montre pas le depart eloigne


def note_manque(forme, cas, cfg):
    m = PHONE_MANQUE.get((forme, cas, cfg))
    if not m:
        return ""
    parts = []
    if m[0]:
        parts.append(f"first {m[0]} s missing")
    if m[1]:
        parts.append(f"last {m[1]} s missing")
    return " (" + ", ".join(parts) + ")"


def existe(base, rel):
    return os.path.exists(os.path.join(base, rel))


def construire(base, bloc, dossier_tel, dossier_rviz, dossier_gifs):
    manque = []
    # ---- tableau des clips
    lignes = ["| Trajectory and disturbance, size 2 | No inner loop | FNTSM | FNTSM and observer |", "|-|-|-|-|"]
    for forme, fl in FORMES:
        for cas, cl in CAS:
            cell = []
            for cfg, _ in CFG:
                nom = f"video_{forme}_x2_{cas}_{cfg}_{bloc:02d}.mp4"
                rt, rr = f"{dossier_tel}/{nom}", f"{dossier_rviz}/{nom}"
                tel = f"[phone]({rt}){note_manque(forme, cas, cfg)}" if existe(base, rt) else "phone pending"
                vue = f"[RViz]({rr})" if existe(base, rr) else "RViz pending"
                if tel.endswith("pending") and "pending" in vue:
                    texte = "pending"
                else:
                    texte = f"{tel}, {vue}"
                if "pending" in texte:
                    manque.append(f"{forme} {cas} {cfg} : {texte}")
                cell.append(texte)
            lignes.append(f"| {fl}, {cl} | " + " | ".join(cell) + " |")
    clips = "\n".join(lignes)
    # ---- apercus animes
    blocs = []
    for forme, cas, phrase in GIFS:
        fl = dict(FORMES)[forme]
        blocs.append(phrase + "\n")
        blocs.append("| | " + " | ".join(n for _, n in GIF_CFG) + " |")
        blocs.append("|-|" + "-|" * len(GIF_CFG))
        for vue, vn in (("phone", "Real robot"), ("rviz", "RViz")):
            cell = []
            for cfg, cn in GIF_CFG:
                rel = f"{dossier_gifs}/{forme}_x2_{cas}_{cfg}_{bloc:02d}_{vue}.gif"
                m_deb = PHONE_MANQUE.get((forme, cas, cfg), (0, 0))[0]
                if vue == "phone" and m_deb >= SEUIL_GIF:
                    cell.append(f"incomplete, the film starts {m_deb} s late")
                elif existe(base, rel):
                    cell.append(f"![{vn}, {fl.lower()}, {dict(CAS)[cas]}, {cn}]({rel})")
                else:
                    cell.append("pending")
                    manque.append(f"GIF {rel}")
            blocs.append(f"| {vn} | " + " | ".join(cell) + " |")
        blocs.append("")
    return "\n".join(blocs).rstrip() + "\n", clips + "\n", manque


def remplacer(texte, nom, contenu):
    motif = re.compile(r"(<!-- " + nom + r":begin -->\n).*?(<!-- " + nom + r":end -->)", re.S)
    if not motif.search(texte):
        return None
    return motif.sub(lambda m: m.group(1) + contenu + m.group(2), texte)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--readme", default="README.md")
    ap.add_argument("--bloc", type=int, default=2, help="bloc d'essais filme (defaut 2)")
    ap.add_argument("--base", default=".", help="dossier racine du depot (ou se trouvent docs/videos et docs/gifs)")
    ap.add_argument("--videos", default="docs/videos")
    ap.add_argument("--rviz", default="docs/videos/rviz")
    ap.add_argument("--gifs", default="docs/gifs")
    ap.add_argument("--dry", action="store_true", help="afficher les blocs sans modifier le README")
    a = ap.parse_args()
    gifs, clips, manque = construire(a.base, a.bloc, a.videos, a.rviz, a.gifs)
    if a.dry:
        print(gifs)
        print(clips)
    else:
        s = open(a.readme, encoding="utf-8").read()
        s1 = remplacer(s, "gifs-v2", gifs)
        s2 = remplacer(s1, "clips-v2", clips) if s1 is not None else None
        if s2 is None:
            sys.exit("marqueurs <!-- gifs-v2:begin --> / <!-- clips-v2:begin --> introuvables dans " + a.readme)
        open(a.readme, "w", encoding="utf-8").write(s2)
        print("README mis a jour :", a.readme)
    print(f"\n{len(manque)} elements en attente (pending)")
    for m in manque[:40]:
        print("   ", m)
    if len(manque) > 40:
        print("    ...")


if __name__ == "__main__":
    main()

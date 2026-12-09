#!/usr/bin/env python3
"""Transforme des clips mp4 (telephone et RViz) en GIF animes legers pour le README.

Un GIF se lit tout seul dans le README sur GitHub, sans lecteur video.
Pour chaque essai de la liste, deux GIF sont produits :
    <essai>_phone.gif  depuis  <videos>/<essai>.mp4
    <essai>_rviz.gif   depuis  <videos>/rviz/<essai>.mp4

Exemple (depuis ~/projet_fntsm/src) :
    python3 tb3_fntsm/scripts/clips_to_gifs.py --videos docs/videos --sortie docs/gifs

Options :
    --videos DOSSIER   dossier des clips telephone (les clips RViz sont dans DOSSIER/rviz)
    --sortie DOSSIER   dossier des GIF
    --essais N1 N2 ... noms des essais (sans video_ ni .mp4) ; par defaut les 10 essais du README
    --largeur 400 --fps 6 --couleurs 96
    --refaire          refaire les GIF deja presents
    --ffmpeg CHEMIN
"""
import argparse
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from decouper_videos import trouver_ffmpeg  # noqa: E402

ESSAIS_DEFAUT = [
    "cercle_nominal_sans", "cercle_nominal_fntsm_dob",
    "huit_nominal_sans", "huit_nominal_fntsm_dob",
    "huit_chocs_fort_sans", "huit_chocs_fort_fntsm_dob",
    "huit_loin10_sans", "huit_loin10_fntsm_dob",
    "huit_loin10_pousse_sans", "huit_loin10_pousse_fntsm_dob",
]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--videos", default="docs/videos")
    ap.add_argument("--sortie", default="docs/gifs")
    ap.add_argument("--essais", nargs="+", default=ESSAIS_DEFAUT)
    ap.add_argument("--largeur", type=int, default=400)
    ap.add_argument("--fps", type=float, default=6)
    ap.add_argument("--couleurs", type=int, default=96)
    ap.add_argument("--refaire", action="store_true")
    ap.add_argument("--ffmpeg")
    a = ap.parse_args()

    ff = trouver_ffmpeg(a.ffmpeg)
    if not ff:
        sys.exit("ffmpeg introuvable : pip install --user imageio-ffmpeg, ou  --ffmpeg CHEMIN")
    videos = os.path.expanduser(a.videos)
    sortie = os.path.expanduser(a.sortie)
    os.makedirs(sortie, exist_ok=True)

    filtre = (f"fps={a.fps:g},scale={a.largeur}:-2:flags=lanczos,split[a][b];"
              f"[a]palettegen=max_colors={a.couleurs}[p];[b][p]paletteuse=dither=bayer:bayer_scale=4")
    total = 0
    manquants = []
    for nom in a.essais:
        for suffixe, dossier in (("phone", videos), ("rviz", os.path.join(videos, "rviz"))):
            src = os.path.join(dossier, f"video_{nom}.mp4")
            dest = os.path.join(sortie, f"{nom}_{suffixe}.gif")
            if not os.path.exists(src):
                manquants.append(src)
                print("MANQUE :", src)
                continue
            if os.path.exists(dest) and not a.refaire:
                print("deja present, ignore :", dest)
                continue
            r = subprocess.run([ff, "-y", "-loglevel", "error", "-i", src, "-an", "-filter_complex", filtre,
                                "-loop", "0", dest])
            if r.returncode != 0:
                print("ECHEC :", dest)
                continue
            mo = os.path.getsize(dest) / 1e6
            total += mo
            print(f"ecrit : {dest}  ({mo:.1f} Mo)" + ("   TROP LOURD, baissez --largeur ou --fps" if mo > 8 else ""))
    print(f"\n{total:.1f} Mo de GIF ecrits dans {sortie}" + (f", {len(manquants)} clips source manquants" if manquants else ""))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""decouper_videos.py - decoupe UN CLIP PAR ESSAI dans les films du telephone, a partir des horodatages des logs.

Principe : le nom d'un film du telephone est l'heure de debut de l'enregistrement (20261208_183538.mp4 = 18:35:38) ; la date de
modification d'un log <cas>__<config>__<rep>.csv est l'heure de FIN de l'essai ; la duree du suivi est lue dans le log (derniere t
moins premiere t des lignes TRACK). On en deduit la position de chaque essai dans chaque film, avec une marge avant / apres.

Usage (dossier des scripts, apres  source ~/projet_fntsm/env.sh ) :
  python3 decouper_videos.py --films ~/Videos/Screencasts/video_reel --dossiers demo_cercle demo_huit \
      --sortie ~/Videos/Screencasts/essais --dry          # montre le plan sans rien decouper
  python3 decouper_videos.py --films ~/Videos/Screencasts/video_reel --dossiers demo_cercle demo_huit \
      --sortie ~/Videos/Screencasts/essais                # decoupe

Sortie : <sortie>/video_<forme>_<cas>_<config>.mp4  (forme = contenu de <dossier>/forme.txt, sinon le nom du dossier ;
         _<rep> ajoute quand un dossier contient plusieurs repetitions).
Enregistrements d'ecran (RViz) : leur nom n'a pas d'heure ; on prend l'heure de fin = date de modification du .webm d'origine
(sinon du .mp4 lui-meme : attention, une conversion en .mp4 donne la date de la conversion, pas celle de l'enregistrement).
  python3 decouper_videos.py --films ~/Videos/Screencasts/screen_viz --dossiers demo_cercle demo_huit \
      --sortie ~/Videos/Screencasts/essais_rviz --hauteur 720 --fps 15
Options : --marge-avant 6 --marge-apres 3 (s) --hauteur 720 (0 = taille d'origine) --crf 23 (plus grand = plus leger) --fps N (0 = inchange)
          --seulement TEXTE (ne traiter que les essais dont le nom contient TEXTE ; avec --refaire pour refaire un seul clip)
          --audio --refaire --ffmpeg CHEMIN
          --tableau FICHIER.md --prefixe-lien docs/videos/ : ecrit le tableau Markdown des videos (lien si le clip existe ou sera decoupe, sinon "pending")
Limites : suppose que le PC et le telephone sont a la meme heure (a 3 s pres) ; regarder chaque clip avant de l'utiliser.
Aucun fichier d'origine n'est modifie.
"""
import argparse
import csv
import datetime as dt
import glob
import os
import re
import shutil
import subprocess
import sys

NOM_LOG = re.compile(r"^(?P<cas>.+?)__(?P<cfg>sans|ff|fntsm|dob|fntsm_dob)__(?P<rep>\d+)\.csv$")
NOM_FILM = re.compile(r"^(?:VID|IMG|PXL_)?(?P<d>\d{8})_?(?P<h>\d{6})")      # AAAAMMJJ_HHMMSS.mp4, VIDAAAAMMJJHHMMSS.mp4, PXL_...


def duree_film(p):
    try:
        import cv2
    except ImportError:
        sys.exit("OpenCV est necessaire pour lire la duree des films (python3 -c 'import cv2' doit marcher).")
    c = cv2.VideoCapture(p)
    n, fps = c.get(cv2.CAP_PROP_FRAME_COUNT), c.get(cv2.CAP_PROP_FPS)
    c.release()
    return n / fps if fps else 0.0


def lire_films(dossier):
    out = []
    for p in sorted(glob.glob(os.path.join(os.path.expanduser(dossier), "*.mp4"))):
        base = os.path.basename(p)
        dur = duree_film(p)
        m = NOM_FILM.match(base)
        if m:
            deb = dt.datetime.strptime(m["d"] + m["h"], "%Y%m%d%H%M%S")
        else:
            web = os.path.splitext(p)[0] + ".webm"
            src = web if os.path.exists(web) else p
            fin = dt.datetime.fromtimestamp(os.path.getmtime(src))
            deb = fin - dt.timedelta(seconds=dur)
            print(f"  (sans heure dans le nom : {base} ; fin = date de {os.path.basename(src)}, {fin:%H:%M:%S}, duree {dur:.0f} s)")
        out.append(dict(path=p, deb=deb, dur=dur))
    return out


def duree_suivi(p):
    t = []
    with open(p, newline="") as f:
        for r in csv.DictReader(f):
            if r.get("state", "TRACK") == "TRACK":
                t.append(float(r["t"]))
    return (t[-1] - t[0]) if len(t) > 1 else 0.0


def forme(d):
    f = os.path.join(d, "forme.txt")
    if os.path.exists(f):
        s = open(f).read().strip().split()
        if s:
            return s[0]
    return os.path.basename(os.path.normpath(d))


def echelle(d):
    """Taille de la trajectoire du dossier (echelle.txt ecrit par run_campagne.sh) ; 1 si absent."""
    f = os.path.join(d, "echelle.txt")
    try:
        return float(open(f).read().strip().replace(",", ".")) if os.path.exists(f) else 1.0
    except ValueError:
        return 1.0


def essais(dossiers):
    out = []
    for d in dossiers:
        d = os.path.expanduser(d)
        fm = forme(d)
        ech = echelle(d)
        tag = "" if ech == 1.0 else f"_x{ech:g}"          # trajectoire agrandie : le nom du clip porte la taille (pas de collision avec les anciens clips)
        fichiers = sorted(os.listdir(d))
        reps = {}
        for f in fichiers:
            m = NOM_LOG.match(f)
            if m:
                reps.setdefault((m["cas"], m["cfg"]), []).append(m["rep"])
        for f in fichiers:
            m = NOM_LOG.match(f)
            if not m:
                continue
            p = os.path.join(d, f)
            fin = dt.datetime.fromtimestamp(os.path.getmtime(p))
            du = duree_suivi(p)
            nom = f"video_{fm}{tag}_{m['cas']}_{m['cfg']}" + (f"_{m['rep']}" if len(reps[(m["cas"], m["cfg"])]) > 1 else "")
            out.append(dict(nom=nom, forme=fm, ech=ech, cas=m["cas"], cfg=m["cfg"], rep=m["rep"], log=p, fin=fin, dur=du,
                            deb=fin - dt.timedelta(seconds=du)))
    return sorted(out, key=lambda e: e["fin"])


def planifier(e, films, avant, apres):
    a, b = e["deb"] - dt.timedelta(seconds=avant), e["fin"] + dt.timedelta(seconds=apres)
    meilleur = None
    for fl in films:
        d0, d1 = fl["deb"], fl["deb"] + dt.timedelta(seconds=fl["dur"])
        rec = (min(b, d1) - max(a, d0)).total_seconds()
        if rec > 0 and (meilleur is None or rec > meilleur[0]):
            meilleur = (rec, fl, d0, d1)
    if meilleur is None:
        return None
    _, fl, d0, d1 = meilleur
    t0, t1 = max(a, d0), min(b, d1)
    note = ""
    if a < d0:
        note += "debut tronque "
    if b > d1:
        note += "fin tronquee "
    man_deb = max(0.0, (d0 - e["deb"]).total_seconds())      # secondes de l'essai AVANT le debut du film
    man_fin = max(0.0, (e["fin"] - d1).total_seconds())      # secondes de l'essai APRES la fin du film
    if man_deb > 0 or man_fin > 0:
        note += "ESSAI INCOMPLET (manque "
        note += " et ".join(x for x in (f"{man_deb:.0f} s au debut" if man_deb > 0 else "", f"{man_fin:.0f} s a la fin" if man_fin > 0 else "") if x)
        note += ") "
    return dict(film=fl["path"], ss=(t0 - d0).total_seconds(), dur=(t1 - t0).total_seconds(), note=note.strip(),
                debut_essai=(e["deb"] - d0).total_seconds(), fin_essai=(e["fin"] - d0).total_seconds())


def court(chemin):
    """Nom court d'un film : HHMMSS si le nom a une heure, sinon le debut du nom."""
    base = os.path.basename(chemin)
    m = NOM_FILM.match(base)
    return m["h"] if m else os.path.splitext(base)[0][-13:]


def mmss(x):
    x = max(0.0, x)
    return f"{int(x // 60)}:{int(x % 60):02d}"


ORDRE_CAS = ["nominal", "chocs_fort", "souffle_libre", "loin10", "loin10_chocs", "loin10_pousse", "loin10_souffle"]
LIB_CAS = {"nominal": "nominal", "chocs_fort": "shocks", "souffle_libre": "blower", "loin10": "start offset", "loin10_chocs": "start offset and shocks",
           "loin10_pousse": "start offset and pushes", "loin10_souffle": "start offset and blower"}
LIB_FORME = {"cercle": "Circle", "huit": "Figure-eight"}


def tableau_markdown(plan, sortie, prefixe, chemin, rviz=None, prefixe_rviz="docs/videos/rviz/"):
    """Tableau Markdown (colonnes : sans, FNTSM, FNTSM + observateur), une ligne par (forme, cas)."""
    cellules = {}
    for e, p in plan:
        cle = (e["forme"], e.get("ech", 1.0), e["cas"])
        dest = os.path.join(sortie, e["nom"] + ".mp4")
        ok = os.path.exists(dest) or p is not None
        ok_rviz = bool(rviz) and os.path.exists(os.path.join(rviz, e["nom"] + ".mp4"))
        if rviz:
            tel = f"[phone]({prefixe}{e['nom']}.mp4)" if ok else "phone pending"
            vue = f"[RViz]({prefixe_rviz}{e['nom']}.mp4)" if ok_rviz else "RViz pending"
            texte = "pending" if not ok and not ok_rviz else f"{tel}, {vue}"
        else:
            texte = f"[video]({prefixe}{e['nom']}.mp4)" if ok else "pending"
        cellules.setdefault(cle, {}).setdefault(e["cfg"], texte)
    def cle_tri(k):
        forme, ech, cas = k
        return (ech, 0 if forme == "cercle" else 1, ORDRE_CAS.index(cas) if cas in ORDRE_CAS else 99, cas)
    lignes = ["| Trajectory and disturbance | No inner loop | FNTSM | FNTSM and observer |", "|-|-|-|-|"]
    for k in sorted(cellules, key=cle_tri):
        c = cellules[k]
        nom = f"{LIB_FORME.get(k[0], k[0].capitalize())}, {LIB_CAS.get(k[2], k[2])}" + ("" if k[1] == 1.0 else f", size x{k[1]:g}")
        lignes.append(f"| {nom} | {c.get('sans', 'pending')} | {c.get('fntsm', 'pending')} | {c.get('fntsm_dob', 'pending')} |")
    with open(chemin, "w", encoding="utf-8") as f:
        f.write("\n".join(lignes) + "\n")
    print("tableau Markdown ecrit :", chemin)


def trouver_ffmpeg(arg):
    if arg:
        return arg
    w = shutil.which("ffmpeg")
    if w:
        return w
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--films", required=True, help="dossier des films du telephone (AAAAMMJJ_HHMMSS.mp4 ou VIDAAAAMMJJHHMMSS.mp4) ou des enregistrements d'ecran .mp4")
    ap.add_argument("--dossiers", nargs="+", required=True, help="dossiers de logs (demo_cercle demo_huit ...)")
    ap.add_argument("--sortie", default="essais")
    ap.add_argument("--marge-avant", type=float, default=6.0)
    ap.add_argument("--marge-apres", type=float, default=3.0)
    ap.add_argument("--hauteur", type=int, default=720, help="hauteur de sortie en pixels (0 = origine)")
    ap.add_argument("--crf", type=int, default=23, help="qualite x264 (plus grand = plus leger ; 23 par defaut)")
    ap.add_argument("--fps", type=float, default=0, help="images par seconde de sortie (0 = inchange ; 15 allege les enregistrements d'ecran)")
    ap.add_argument("--tableau", help="ecrire le tableau Markdown des videos dans ce fichier")
    ap.add_argument("--prefixe-lien", default="docs/videos/", help="dossier des clips vu depuis le README (pour --tableau)")
    ap.add_argument("--seulement", help="ne traiter que les essais dont le nom contient ce texte (ex. loin10_sans), pour en refaire un seul avec --refaire")
    ap.add_argument("--audio", action="store_true")
    ap.add_argument("--rviz", help="dossier des clips RViz deja decoupes : le tableau (--tableau) ajoute alors un lien RViz a cote du lien telephone")
    ap.add_argument("--prefixe-rviz", default="docs/videos/rviz/", help="debut des liens vers les clips RViz dans le tableau")
    ap.add_argument("--refaire", action="store_true", help="refaire aussi les fichiers deja produits")
    ap.add_argument("--dry", action="store_true", help="afficher le plan, ne rien decouper")
    ap.add_argument("--ffmpeg", help="chemin de ffmpeg (sinon : PATH, puis imageio-ffmpeg)")
    a = ap.parse_args()

    films = lire_films(a.films)
    if not films:
        sys.exit("aucun film AAAAMMJJ_HHMMSS.mp4 dans " + a.films)
    es = essais(a.dossiers)
    if a.seulement:
        es = [e for e in es if a.seulement in e["nom"]]
        if not es:
            sys.exit(f"aucun essai ne contient '{a.seulement}'")
    print(f"{len(films)} films, {len(es)} essais\n")
    print(f"{'essai':<46}{'fin (log)':>10}  {'film':<13}{'essai dans le film':<20} remarque")
    plan = []
    for e in es:
        p = planifier(e, films, a.marge_avant, a.marge_apres)
        plan.append((e, p))
        if p is None:
            print(f"{e['nom']:<46}{e['fin']:%H:%M:%S}  {'-- AUCUN FILM --'}")
        else:
            print(f"{e['nom']:<46}{e['fin']:%H:%M:%S}  {court(p['film']):<13}"
                  f"{mmss(p['debut_essai'])} a {mmss(p['fin_essai']):<12} {p['note']}")
    manquants = [e["nom"] for e, p in plan if p is None]
    print(f"\n{len(plan) - len(manquants)} essais dans un film, {len(manquants)} sans film.")
    sortie = os.path.expanduser(a.sortie)
    if a.tableau:
        tableau_markdown(plan, sortie, a.prefixe_lien, os.path.expanduser(a.tableau),
                         os.path.expanduser(a.rviz) if a.rviz else None, a.prefixe_rviz)
    if a.dry:
        return
    ff = trouver_ffmpeg(a.ffmpeg)
    if not ff:
        sys.exit("ffmpeg introuvable : pip install --user imageio-ffmpeg, ou  --ffmpeg CHEMIN")
    os.makedirs(sortie, exist_ok=True)
    n = 0
    ignores = 0
    for e, p in plan:
        if p is None:
            continue
        dest = os.path.join(sortie, e["nom"] + ".mp4")
        if os.path.exists(dest) and not a.refaire:
            print("deja present, ignore :", dest)
            ignores += 1
            continue
        cmd = [ff, "-nostdin", "-y", "-loglevel", "error", "-ss", f"{p['ss']:.2f}", "-i", p["film"], "-t", f"{p['dur']:.2f}"]
        filtres = []
        if a.fps:
            filtres.append(f"fps={a.fps:g}")
        if a.hauteur:
            filtres.append(f"scale=-2:{a.hauteur}")
        if filtres:
            cmd += ["-vf", ",".join(filtres)]
        cmd += ["-c:v", "libx264", "-crf", str(a.crf), "-preset", "veryfast", "-pix_fmt", "yuv420p"]
        cmd += ["-c:a", "aac"] if a.audio else ["-an"]
        cmd += ["-movflags", "+faststart", dest]
        r = subprocess.run(cmd)
        if r.returncode != 0:
            print("ECHEC :", e["nom"])
            continue
        n += 1
        print("ecrit :", dest)
    print(f"\n{n} clips ecrits dans {sortie}" + (f" ({ignores} deja presents, ignores ; --refaire pour les refaire)" if ignores else ""))


if __name__ == "__main__":
    main()

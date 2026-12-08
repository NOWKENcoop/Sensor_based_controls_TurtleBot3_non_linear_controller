#!/usr/bin/env python3
"""
analyse_video.py - POSITION REELLE du robot (video d'un smartphone, vue du dessus) comparee a l'odometrie et a la trajectoire.

Pourquoi : sous la force du souffleur, les roues peuvent retenir le robot : /odom (donc RViz et le log) croit alors suivre la ligne
alors que le robot a bouge. La video est un temoin independant des roues. Pour chaque rafale, ce script donne :
  - le pic de l'ecart de la TRACE REELLE a la trajectoire (meme definition que analyse_retour.py), et celui de l'odometrie ;
  - l'ecart maximal entre position reelle et position odometrique, a chaque instant (= ce que les roues ne voient pas) ;
  - la rotation parasite du robot (cap reel moins cap odometrique) ;
  - l'ecart 0,5 s avant la rafale suivante et le temps de retour sous le seuil (comme analyse_retour.py).

Montage (detail dans le README) : smartphone fixe au-dessus de la zone, objectif vers le bas, 1080p / 30 im/s, mise au point et exposition
verrouillees ; 4 reperes aux coins d'un rectangle L x H (defaut 1,2 x 0,8 m) A LA MEME HAUTEUR que les pastilles du robot ; 2 pastilles de
couleurs vives et differentes sur le dessus du robot, sur son axe longitudinal, de part et d'autre de l'axe des roues (le milieu des deux
pastilles = le point que l'odometrie suit). La video demarre robot immobile, au moins 2 s avant le depart, et se termine apres l'arret.

Usage (dossier des scripts) :
  python3 analyse_video.py essai.mp4 pilote/souffle_rafales__fntsm_dob__01.csv --rect 1.2 0.8 --fig video.png
    -> une fenetre s'ouvre sur la 1re image : cliquer les 4 reperes (sens inverse des aiguilles d'une montre, le 1er cote = L),
       puis la pastille AVANT du robot, puis la pastille ARRIERE ; Entree pour valider (Echap pour recommencer).
  Sans ecran : --pixels "u1,v1;u2,v2;u3,v3;u4,v4" --pastilles "uavant,vavant;uarriere,varriere" (pixels de la 1re image)
Options : --t0 5.0 --periode 4.0 --duree-choc 1.0 --seuil 10 (horaire des rafales du log, comme analyse_retour.py)
          --sortie fichier.csv (trajectoire reelle alignee) ; --echelle (ajuste aussi l'echelle : diagnostic de hauteur des reperes)
          --tol-couleur 10 (teinte, demi-largeur sur 180) ; --cadre N (image de calibration, defaut 0)
Conseil : filmer aussi UN ESSAI TEMOIN sans souffler et le dépouiller de la meme facon : son ecart reel / odometrie donne le bruit de mesure.
"""
import argparse
import math
import os
import sys

import numpy as np

try:
    import cv2
except ImportError:
    raise SystemExit("OpenCV est necessaire : python3 -c \"import cv2\" doit marcher (paquet python3-opencv, ou pip install opencv-python)")

from analyse_retour import lire, ecart_trace, chocs, resume, vir          # memes definitions que l'analyse des chocs


# ----------------------------------------------------------------------------------------------------------- video

def ouvrir(path):
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        raise SystemExit(f"{path} : video illisible")
    return cap


def image_n(path, n):
    cap = ouvrir(path)
    cap.set(cv2.CAP_PROP_POS_FRAMES, n)
    ok, fr = cap.read()
    cap.release()
    if not ok:
        raise SystemExit(f"{path} : image {n} introuvable")
    return fr


def cliquer(frame, consignes, largeur_max=1400, hauteur_max=800):
    """Fenetre OpenCV : une consigne par clic (coordonnees en pixels de l'image d'origine). Echap = recommencer, Entree = valider."""
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")) and sys.platform.startswith("linux"):
        raise SystemExit("Pas d'ecran graphique (variable DISPLAY absente).\n"
                         "Donner les pixels a la main : --pixels \"u1,v1;u2,v2;u3,v3;u4,v4\" --pastilles \"uavant,vavant;uarriere,varriere\"")
    h, w = frame.shape[:2]
    k = min(1.0, largeur_max / w, hauteur_max / h)
    base = cv2.resize(frame, (int(w * k), int(h * k))) if k < 1 else frame.copy()
    pts = []
    nom = "analyse_video - cliquer (Entree = valider, Echap = recommencer)"

    def surclic(ev, x, y, flags, param):
        if ev == cv2.EVENT_LBUTTONDOWN and len(pts) < len(consignes):
            pts.append((x / k, y / k))

    try:
        cv2.namedWindow(nom, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(nom, surclic)
        while True:
            img = base.copy()
            for i, (u, v) in enumerate(pts):
                cv2.circle(img, (int(u * k), int(v * k)), 6, (0, 255, 255), 2, cv2.LINE_AA)
                cv2.putText(img, str(i + 1), (int(u * k) + 8, int(v * k) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
            txt = consignes[len(pts)] if len(pts) < len(consignes) else "Entree pour valider, Echap pour recommencer"
            cv2.rectangle(img, (0, 0), (img.shape[1], 34), (0, 0, 0), -1)
            cv2.putText(img, txt, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.imshow(nom, img)
            c = cv2.waitKey(30) & 0xFF
            if c == 27:
                pts.clear()
            elif c in (10, 13) and len(pts) == len(consignes):
                break
        cv2.destroyAllWindows()
    except cv2.error as e:
        raise SystemExit("Pas de fenetre graphique disponible (" + str(e).splitlines()[-1] + ").\n"
                         "Donner les pixels a la main : --pixels \"u1,v1;u2,v2;u3,v3;u4,v4\" --pastilles \"uavant,vavant;uarriere,varriere\"")
    return pts


def parse_pts(s, n, nom):
    try:
        pts = [tuple(float(x) for x in p.split(",")) for p in s.split(";") if p.strip()]
    except ValueError:
        raise SystemExit(f"{nom} : format attendu \"u,v;u,v;...\"")
    if len(pts) != n or any(len(p) != 2 for p in pts):
        raise SystemExit(f"{nom} : {n} points \"u,v\" attendus")
    return pts


def calibrer_couleur(frame, uv, tol):
    """Teinte / saturation / valeur autour du clic -> reglage du masque."""
    u, v = int(round(uv[0])), int(round(uv[1]))
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    h0 = int(np.median(hsv[max(v - 3, 0):v + 4, max(u - 3, 0):u + 4, 0]))
    s0 = int(np.median(hsv[max(v - 3, 0):v + 4, max(u - 3, 0):u + 4, 1]))
    v0 = int(np.median(hsv[max(v - 3, 0):v + 4, max(u - 3, 0):u + 4, 2]))
    return dict(h=h0, tol=tol, smin=max(70, int(0.5 * s0)), vmin=max(60, int(0.5 * v0)), s0=s0, v0=v0)


def masque(hsv, cal):
    dh = np.abs(hsv[..., 0].astype(np.int16) - cal["h"])
    dh = np.minimum(dh, 180 - dh)                                         # teinte circulaire
    m = (dh <= cal["tol"]) & (hsv[..., 1] >= cal["smin"]) & (hsv[..., 2] >= cal["vmin"])
    m = m.astype(np.uint8) * 255
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def centre(hsv, cal, prev, rayon, aire_ref):
    """Centre (pixels, sous-pixel) de la pastille : plus grande tache de la bonne couleur (dans une fenetre autour de la position precedente)."""
    H, W = hsv.shape[:2]
    if prev is not None:
        u0, v0 = int(max(prev[0] - rayon, 0)), int(max(prev[1] - rayon, 0))
        u1, v1 = int(min(prev[0] + rayon, W)), int(min(prev[1] + rayon, H))
    else:
        u0, v0, u1, v1 = 0, 0, W, H
    if u1 - u0 < 5 or v1 - v0 < 5:
        return None, 0
    m = masque(hsv[v0:v1, u0:u1], cal)
    n, lab, st, cen = cv2.connectedComponentsWithStats(m, connectivity=8)
    if n <= 1:
        return None, 0
    i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    aire = int(st[i, cv2.CC_STAT_AREA])
    if aire_ref and aire < 0.3 * aire_ref:
        return None, aire
    return (cen[i][0] + u0, cen[i][1] + v0), aire


def suivre(path, cals, uv0, cadre, rayon=140):
    """Parcourt la video : positions (pixels) des deux pastilles a chaque image, et instants."""
    cap = ouvrir(path)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    n_tot = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    T, A, B = [], [], []
    prev = [None, None]
    perdu = [0, 0]
    aire_ref = [None, None]
    i = 0
    while True:
        ok, fr = cap.read()
        if not ok:
            break
        t_ms = cap.get(cv2.CAP_PROP_POS_MSEC)
        hsv = cv2.cvtColor(fr, cv2.COLOR_BGR2HSV)
        res = []
        for j in (0, 1):
            if i == cadre:
                p, a = centre(hsv, cals[j], uv0[j], 40, None)               # 1re detection : autour du clic
                if p is None:
                    raise SystemExit(f"pastille {'avant' if j == 0 else 'arriere'} introuvable autour du point clique ou indique, image {cadre} : "
                                     "cliquer au centre de la pastille, robot au repos (--cadre N pour choisir l'image), et verifier --tol-couleur")
                aire_ref[j] = a
            else:
                p, a = centre(hsv, cals[j], prev[j] if perdu[j] < 8 else None, rayon, aire_ref[j])
            if p is None:
                perdu[j] += 1
            else:
                perdu[j] = 0
                prev[j] = p
            res.append(p)
        T.append((t_ms / 1000.0, i))
        A.append(res[0] if res[0] is not None else (np.nan, np.nan))
        B.append(res[1] if res[1] is not None else (np.nan, np.nan))
        i += 1
    cap.release()
    T = np.array(T)
    t = T[:, 0]
    if len(t) < 3 or not np.all(np.diff(t) > 0) or t[-1] <= 0:                 # horodatage absent ou non monotone : cadence nominale
        t = T[:, 1] / fps
    return t, np.array(A, float), np.array(B, float), fps


# ------------------------------------------------------------------------------------------------- geometrie

def kabsch(A, B, echelle=False):
    """Transformation (s, R, t) minimisant ||s R a + t - b|| (rotation propre ; echelle libre seulement si demandee)."""
    ma, mb = A.mean(0), B.mean(0)
    A0, B0 = A - ma, B - mb
    U, S, Vt = np.linalg.svd(A0.T @ B0)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1.0, d])
    R = Vt.T @ D @ U.T
    s = (S * np.array([1.0, d])).sum() / (A0 ** 2).sum() if echelle else 1.0
    t = mb - s * (R @ ma)
    res = (s * (A @ R.T) + t) - B
    return s, R, t, float(np.sqrt((res ** 2).sum(1).mean()))


def appliquer(s, R, t, Q):
    return s * (Q @ R.T) + t


def interp2(t_src, Q, t_new):
    ok = np.isfinite(Q[:, 0])
    if ok.sum() < 5:
        return np.full((len(t_new), 2), np.nan)
    x = np.interp(t_new, t_src[ok], Q[ok, 0], left=np.nan, right=np.nan)
    y = np.interp(t_new, t_src[ok], Q[ok, 1], left=np.nan, right=np.nan)
    # pas d'interpolation a travers un trou de plus de 0,3 s
    idx = np.searchsorted(t_src[ok], t_new)
    idx = np.clip(idx, 1, ok.sum() - 1)
    trou = (t_src[ok][idx] - t_src[ok][idx - 1]) > 0.3
    x[trou], y[trou] = np.nan, np.nan
    return np.stack([x, y], 1)


def debut_mouvement(t, Q, seuil_mm=3.0, repos_s=0.4):
    """Instant ou le robot (positions Q en metres, NaN permis) s'ecarte de plus de seuil_mm de sa position initiale.
    repos_s > 0 (video) : la position de repos est la mediane des repos_s premieres secondes, qui doivent etre immobiles.
    repos_s = 0 (log, qui commence au depart du suivi) : la position de repos est le 1er echantillon."""
    ok = np.isfinite(Q[:, 0])
    t, Q = t[ok], Q[ok]
    if repos_s > 0:
        m0 = (t - t[0]) <= repos_s
        if m0.sum() < 3:
            raise SystemExit("video trop courte au debut : il faut au moins 0,5 s robot immobile avant le depart")
        Q0 = np.median(Q[m0], axis=0)
    else:
        m0 = np.zeros(len(t), bool)
        Q0 = Q[0]
    d = 1000.0 * np.linalg.norm(Q - Q0, axis=1)
    if m0.any() and d[m0].max() > seuil_mm:
        raise SystemExit(f"le robot bouge deja au debut de la video (ecart {d[m0].max():.1f} mm) ou les pastilles sont mal suivies : "
                         "demarrer la video robot immobile, 2 s avant le depart")
    ko = d > seuil_mm
    for i in range(len(ko) - 2):
        if ko[i:i + 3].all():
            return float(t[i])
    raise SystemExit("aucun mouvement du robot detecte")


def affiner_decalage(t, P, Qv, tv, off0, fen, echelle, demi=0.3, pas=0.01):
    """Decalage video/log : on cherche delta (+-demi s autour de l'estimation par le debut du mouvement) qui minimise le residu
    de l'alignement rigide sur la fenetre d'avant les rafales (zone ou l'odometrie est la verite). Interpolation parabolique."""
    ds = np.arange(-demi, demi + 1e-9, pas)
    r = []
    for d in ds:
        Qi = interp2(tv, Qv, t + off0 + d)
        ok = fen & np.isfinite(Qi[:, 0])
        r.append(kabsch(Qi[ok], P[ok], echelle)[3] if ok.sum() > 15 else np.inf)
    r = np.array(r)
    i = int(np.argmin(r))
    d = float(ds[i])
    if 0 < i < len(ds) - 1 and np.isfinite(r[i - 1]) and np.isfinite(r[i + 1]):
        den = r[i - 1] - 2 * r[i] + r[i + 1]
        if den > 0:
            d += 0.5 * pas * (r[i - 1] - r[i + 1]) / den
    return off0 + d, float(r[i])


def angle_diff(a, b):
    return np.arctan2(np.sin(a - b), np.cos(a - b))


# ------------------------------------------------------------------------------------------------------ main

def lire_cap(path):
    import csv
    rows = [r for r in csv.DictReader(open(path)) if r["state"] == "TRACK"]
    return np.unwrap(np.array([float(r["phi"]) for r in rows]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("video")
    ap.add_argument("log", help="log CSV du noeud du MEME essai")
    ap.add_argument("--rect", nargs=2, type=float, default=[1.2, 0.8], metavar=("L", "H"), help="rectangle des 4 reperes en m (defaut 1,2 x 0,8)")
    ap.add_argument("--pixels", help="les 4 reperes en pixels de l'image de calibration, \"u,v;u,v;u,v;u,v\" (sans fenetre)")
    ap.add_argument("--pastilles", help="pastille avant puis arriere en pixels, \"u,v;u,v\" (sans fenetre)")
    ap.add_argument("--cadre", type=int, default=0, help="numero de l'image de calibration (robot au repos), defaut 0")
    ap.add_argument("--tol-couleur", type=int, default=10)
    ap.add_argument("--t0", type=float, default=5.0)
    ap.add_argument("--periode", type=float, default=4.0)
    ap.add_argument("--duree-choc", type=float, default=1.0)
    ap.add_argument("--seuil", type=float, default=10.0)
    ap.add_argument("--echelle", action="store_true", help="ajuste aussi l'echelle video -> odometrie (diagnostic de la hauteur des reperes)")
    ap.add_argument("--sortie", help="CSV de la trajectoire reelle alignee")
    ap.add_argument("--fig", help="figure PNG")
    a = ap.parse_args()

    # 1. calibration : reperes du sol + couleurs des pastilles
    fr0 = image_n(a.video, a.cadre)
    L, Hh = a.rect
    if a.pixels and a.pastilles:
        marques, pastilles = parse_pts(a.pixels, 4, "--pixels"), parse_pts(a.pastilles, 2, "--pastilles")
    else:
        pts = cliquer(fr0, ["Repere 1 (coin, sens inverse des aiguilles d'une montre ; 1->2 = cote L)", "Repere 2", "Repere 3", "Repere 4",
                            "Pastille AVANT du robot (au centre)", "Pastille ARRIERE du robot (au centre)"])
        marques, pastilles = pts[:4], pts[4:]
    cals = [calibrer_couleur(fr0, p, a.tol_couleur) for p in pastilles]
    print(f"pastille avant : teinte {cals[0]['h']}/180, saturation {cals[0]['s0']}, valeur {cals[0]['v0']} ; "
          f"arriere : teinte {cals[1]['h']}, saturation {cals[1]['s0']}, valeur {cals[1]['v0']}")
    dh = abs(cals[0]["h"] - cals[1]["h"])
    if min(dh, 180 - dh) < 2 * a.tol_couleur + 4:
        print("ATTENTION : les deux pastilles ont des teintes trop proches : prendre deux couleurs tres differentes (vert / rose, par exemple)")

    # 2. suivi des pastilles
    print("suivi des pastilles dans la video ...")
    tv, PA, PB, fps = suivre(a.video, cals, pastilles, a.cadre)
    perdus = float(np.mean(~(np.isfinite(PA[:, 0]) & np.isfinite(PB[:, 0]))))
    print(f"{len(tv)} images, {fps:.1f} im/s, {100 * perdus:.1f} % d'images sans les deux pastilles")
    if perdus > 0.2:
        raise SystemExit("trop d'images sans pastilles : verifier l'eclairage, les couleurs (--tol-couleur), ou l'image de calibration (--cadre)")

    def projeter(ordre):
        """Pixels -> metres pour une attribution donnee des 4 reperes aux coins (0,0), (L,0), (L,H), (0,H)."""
        Hm = cv2.getPerspectiveTransform(np.array(ordre, np.float32), np.array([[0, 0], [L, 0], [L, Hh], [0, Hh]], np.float32))

        def vm(P):
            out = np.full_like(P, np.nan)
            ok_ = np.isfinite(P[:, 0])
            out[ok_] = cv2.perspectiveTransform(P[ok_].astype(np.float32)[None], Hm)[0]
            return out
        A_m, B_m = vm(PA), vm(PB)
        return 0.5 * (A_m + B_m), np.arctan2(A_m[:, 1] - B_m[:, 1], A_m[:, 0] - B_m[:, 0])   # milieu des pastilles ; cap arriere -> avant

    Qv, phi_v = projeter(marques)

    # 3. log, synchronisation (debut du mouvement) et alignement (avant la 1re rafale : odometrie = verite)
    t, P, R, W = lire(a.log)
    phi_o = lire_cap(a.log)
    on_log = debut_mouvement(t, P, repos_s=0)
    on_vid = debut_mouvement(tv, Qv)
    off = on_vid - on_log                                                      # t_video = t_log + off (estimation grossiere)
    fen = (t >= on_log + 1.0) & (t <= a.t0 - 0.2)
    if fen.sum() < 20:
        raise SystemExit("fenetre d'alignement trop courte avant la 1re rafale (il faut du suivi entre 1 s apres le depart et 0,2 s avant la 1re rafale)")
    off_grossier = off
    # l'ordre des clics est une source d'erreur frequente (sens des aiguilles d'une montre, ou 1er cote = H au lieu de L) :
    # on essaie les 4 attributions utiles et on garde celle qui recolle le mieux l'odometrie avant les rafales
    base = list(marques)
    cands = []
    for sens in (0, 1):
        liste = base if sens == 0 else base[::-1]
        for k in (0, 1):
            ordre = liste[k:] + liste[:k]
            Qc, phc = projeter(ordre)
            try:
                oc, rc = affiner_decalage(t, P, Qc, tv, off_grossier, fen, a.echelle)
            except Exception:
                oc, rc = off_grossier, float("inf")
            cands.append((rc, sens, k, oc, Qc, phc))
    r_id = cands[0][0]
    best = min(cands, key=lambda c: c[0])
    if best is not cands[0] and best[0] < 0.5 * r_id and r_id > 0.004:
        pb = {(1, 0): "reperes pris dans le sens des aiguilles d'une montre", (0, 1): "1er cote clique = H au lieu de L",
              (1, 1): "reperes pris dans le sens des aiguilles d'une montre"}[(best[1], best[2])]
        print(f"ATTENTION : {pb} : corrige automatiquement (residu {1000 * r_id:.1f} -> {1000 * best[0]:.1f} mm). "
              "Pour eviter ce message : sens INVERSE des aiguilles d'une montre, le 1er cote clique = L (1,2 m).")
        _, _, _, off, Qv, phi_v = best
    else:
        _, _, _, off, Qv, phi_v = cands[0]
    Qi = interp2(tv, Qv, t + off)
    ok = fen & np.isfinite(Qi[:, 0])
    s, Rr, tt, rms = kabsch(Qi[ok], P[ok], a.echelle)
    Qa_t = appliquer(s, Rr, tt, Qi)                                            # position reelle (repere odometrie) aux instants du log
    rot = math.atan2(Rr[1, 0], Rr[0, 0])
    phi_vt = np.interp(t + off, tv, np.unwrap(np.nan_to_num(phi_v, nan=0.0))) + rot
    dphi = angle_diff(phi_vt, phi_o)
    dphi = dphi - np.median(dphi[ok])                                          # decalage fixe des pastilles par rapport a l'axe du robot
    print(f"debut du mouvement : log {on_log:.2f} s, video {on_vid:.2f} s -> decalage {off_grossier:.2f} s, affine a {off:.3f} s")
    print(f"alignement avant la 1re rafale ({ok.sum()} points) : RMS {1000 * rms:.1f} mm" + (f", echelle {s:.4f}" if a.echelle else "")
          + ("   <-- eleve : essai temoin / hauteur des reperes / pastilles a verifier" if rms > 0.004 else "   (bruit de mesure)"))

    d_vid = ecart_trace(Qa_t, R)                                               # ecart de la trace REELLE a la trajectoire
    d_odo = ecart_trace(P, R)
    d_vo = 1000.0 * np.linalg.norm(Qa_t - P, axis=1)                           # reel - odometrie, a chaque instant (mm)
    valide = np.isfinite(d_vid)
    if (~valide).mean() > 0.2:
        print(f"ATTENTION : {100 * (~valide).mean():.0f} % du log sans position video (video trop courte ?)")
    d_vid_f = np.where(valide, d_vid, np.nan)

    # 4. rafale par rafale
    Lv = chocs(t, np.nan_to_num(d_vid_f, nan=0.0), a.t0, a.periode, a.duree_choc, a.seuil)
    Lo = chocs(t, d_odo, a.t0, a.periode, a.duree_choc, a.seuil)
    print(f"\n{len(Lv)} rafales de {vir(a.duree_choc)} s toutes les {vir(a.periode)} s   (mm ; cap en degres)")
    print("  rafale  debut(s) | pic REEL  pic ODOM | reel-odom max  cap parasite max | reel avant suivant  retour reel(s)")
    for (n, deb, pic, avant, ret, okc), lo in zip(Lv, Lo):
        suiv = min(deb + a.periode, t[-1])
        m = (t >= deb) & (t < suiv) & valide
        vo = float(d_vo[m].max()) if m.any() else float("nan")
        dp = float(np.degrees(np.abs(dphi[m]).max())) if m.any() else float("nan")
        print(f"  {n:6d}  {vir(deb):>7} | {vir(pic):>8}  {vir(lo[2]):>8} | {vir(vo):>13}  {vir(dp):>15} | {vir(avant):>18}  "
              f"{vir(ret) if ret is not None else 'non':>14}" + ("" if okc else "   (dernier : non compte)"))
    rv, ro = resume(Lv), resume(Lo)
    m5 = (t >= a.t0) & valide
    print("\nRESUME (apres le debut des rafales)")
    print(f"{'':22s} {'moyen':>6} {'max':>6} | {'pic moyen':>9} {'avant suivant':>13} {'revenus':>8} {'retour moyen':>12}")
    for nom, d, r in (("position REELLE (video)", d_vid_f, rv), ("odometrie (log)", d_odo, ro)):
        print(f"{nom:22s} {vir(float(np.nanmean(d[m5]))):>6} {vir(float(np.nanmax(d[m5]))):>6} | {vir(r['pic']):>9} {vir(r['avant']):>13} "
              f"{str(r['revenus']) + '/' + str(r['n']):>8} {(vir(r['retour']) + ' s') if r['retour'] is not None else '-':>12}")
    print(f"ecart reel - odometrie : moyen {vir(float(np.nanmean(d_vo[m5])))} mm, max {vir(float(np.nanmax(d_vo[m5])))} mm "
          f"(bruit de mesure estime avant les rafales : {vir(1000 * rms)} mm RMS)")
    print("Lecture : si « pic REEL » depasse nettement « pic ODOM » et le bruit de mesure, l'odometrie sous-estimait l'ecart reel (glissement).")

    if a.sortie:
        import csv
        with open(a.sortie, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "x_reel", "y_reel", "x_odom", "y_odom", "xr", "yr", "ecart_reel_mm", "ecart_odom_mm", "reel_moins_odom_mm", "cap_parasite_deg"])
            for i in range(len(t)):
                w.writerow([f"{t[i]:.3f}", f"{Qa_t[i, 0]:.4f}", f"{Qa_t[i, 1]:.4f}", f"{P[i, 0]:.4f}", f"{P[i, 1]:.4f}", f"{R[i, 0]:.4f}", f"{R[i, 1]:.4f}",
                            f"{d_vid[i]:.2f}", f"{d_odo[i]:.2f}", f"{d_vo[i]:.2f}", f"{np.degrees(dphi[i]):.2f}"])
        print("trajectoire reelle alignee :", a.sortie)
    if a.fig:
        figure(t, P, R, Qa_t, d_odo, d_vid_f, a.t0, a.periode, a.duree_choc, a.seuil, a.fig)
        print("figure :", a.fig)


def figure(t, P, R, Q, d_odo, d_vid, t0, periode, duree, seuil, chemin):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ENC, ENC2, GRILLE, BANDE = "#0b0b0b", "#52514e", "#e3e2dd", "#eceae6"
    BLEU, ORANGE, GRIS = "#2a78d6", "#eb6834", "#b9b8b2"
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 4.6), dpi=160, gridspec_kw={"width_ratios": [1, 1.25]})
    fig.patch.set_facecolor("#fcfcfb")
    for ax in (ax1, ax2):
        ax.set_facecolor("#fcfcfb")
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            ax.spines[sp].set_color("#c9c8c2")
        ax.tick_params(colors=ENC2, labelsize=8.5)
    ax1.plot(R[:, 0], R[:, 1], color=GRIS, lw=5, solid_capstyle="round", label="trajectoire", zorder=1)
    ax1.plot(P[:, 0], P[:, 1], color=BLEU, lw=1.4, label="odométrie", zorder=2)
    ax1.plot(Q[:, 0], Q[:, 1], color=ORANGE, lw=1.4, label="position réelle (vidéo)", zorder=3)
    k = 0
    while t0 + k * periode < t[-1]:
        i = int(np.argmin(np.abs(t - (t0 + k * periode))))
        ax1.plot(Q[i, 0], Q[i, 1], "o", ms=5, mfc="#fcfcfb", mec=ENC, mew=1.2, zorder=4)
        k += 1
    ax1.set_aspect("equal", adjustable="datalim")
    ax1.set_xlabel("x (m) ; ronds : début de chaque rafale", color=ENC2, fontsize=9)
    ax1.set_ylabel("y (m)", color=ENC2, fontsize=9)
    ax1.set_title("Trajectoire", loc="left", fontsize=11, color=ENC, fontweight="bold")
    ax1.legend(frameon=False, fontsize=8.5, loc="upper left", bbox_to_anchor=(0.0, -0.18), ncol=3, labelcolor=ENC)
    tmax = t[-1]
    k = 0
    while t0 + k * periode < tmax:
        ax2.axvspan(t0 + k * periode, min(t0 + k * periode + duree, tmax), color=BANDE, lw=0, zorder=0)
        k += 1
    ax2.axhline(seuil, color=ENC2, lw=0.8, ls=(0, (4, 3)), zorder=1)
    ax2.text(0.2, seuil, f"seuil {vir(seuil, 0)} mm", va="bottom", ha="left", fontsize=8, color=ENC2)
    ax2.plot(t, d_odo, color=BLEU, lw=1.6, label="odométrie", zorder=3)
    ax2.plot(t, d_vid, color=ORANGE, lw=1.6, label="position réelle (vidéo)", zorder=4)
    ax2.set_xlim(0, tmax); ax2.set_ylim(bottom=0)
    ax2.set_xlabel("temps de suivi (s) ; bandes grises : rafales", color=ENC2, fontsize=9)
    ax2.set_ylabel("écart de la trace à la trajectoire (mm)", color=ENC2, fontsize=9)
    ax2.set_title("Ce que le robot croit et ce qui se passe réellement", loc="left", fontsize=11, color=ENC, fontweight="bold")
    ax2.grid(axis="y", color=GRILLE, lw=0.7); ax2.set_axisbelow(True)
    ax2.legend(frameon=False, fontsize=8.5, loc="upper left", bbox_to_anchor=(0.0, -0.18), ncol=2, labelcolor=ENC)
    fig.tight_layout()
    fig.savefig(chemin, facecolor=fig.get_facecolor())
    plt.close(fig)


if __name__ == "__main__":
    main()

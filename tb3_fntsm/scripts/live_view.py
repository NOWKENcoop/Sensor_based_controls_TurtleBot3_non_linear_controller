#!/usr/bin/env python3
"""
live_view.py - visualiseur du suivi de trajectoire : carte avec la trajectoire DESSINEE D'AVANCE, dont chaque troncon
change de couleur (selon l'erreur) quand le robot le parcourt ; marques de la perturbation sur la carte et sur la
frise du temps ; robot REEL et JUMEAU NUMERIQUE cote a cote au MEME instant de suivi.

Ce que l'on lit sur l'ecran
  - trait gris epais : la trajectoire de reference, dessinee avant le depart ; un troncon devient VERT / JAUNE / ROUGE
    (echelle en mm, --echelle) au passage du robot, selon l'erreur de position au moment du passage ; il redevient gris
    a chaque nouveau tour (la frise du bas garde tout l'historique)
  - triangle : le robot (orange pendant la perturbation) ; cercle blanc : le point de reference qu'il doit atteindre
  - triangle ▶ orange : ou sur la trajectoire la perturbation COMMENCE ; carre ■ orange : ou elle FINIT
  - frise du bas : erreur en fonction du temps, bande orange = fenetre de perturbation, trait vertical = instant courant
  - l'erreur affichee est celle que voit le controleur (pose /odom vieillie, README §7) ; --mesure ecart colore plutot
    la distance a la trajectoire (ecart lateral), qui ne compte pas le retard le long du trajet

Quatre modes
  python3 live_view.py --previsu --campagne gain_w:fntsm_dob      # AVANT l'essai : jumeau seul, voir ou tombe la perturbation
  python3 live_view.py --reel --jumeau                            # PENDANT l'essai : robot reel (+ jumeau) en temps reel
  python3 live_view.py --rejouer campagne/gain_w__sans__01.csv --jumeau   # APRES : rejouer un log, compare au jumeau
  python3 live_view.py --rejouer LOG.csv --gif demo.gif           # pour la soutenance : fichier GIF (--mp4 si ffmpeg)
  python3 live_view.py --rejouer essai1.csv --campagne gain_w:fntsm_dob --jumeau   # log a nom libre : dire quel cas/config c'etait
  (--png image.png --instant 20 : une image fixe a l'instant 20 s de suivi, pour le rapport)

Temps reel : lancer d'abord ce visualiseur (apres  source ~/projet_fntsm/env.sh), puis dans un autre terminal le noeud
avec  -p viz:=true  (le noeud publie la trajectoire et l'etat ; sans cette option rien ne change dans ses essais).
Gazebo : meme visualiseur, dans le terminal du domaine ROS de Gazebo (autre domaine que celui du robot : ROS_DOMAIN_ID
different), avec le noeud lance en  -p viz:=true -p use_sim_time:=true ; le jumeau (--jumeau) n'a alors pas de raison d'etre.
Le jumeau est calcule par jumeau.py avec les memes parametres que le noeud (modele identifie sur CO-ROBOT09).
Espace : pause (rejeu).
"""
import argparse
import csv
import json
import math
import os
import queue
import subprocess
import sys
import tempfile
import threading
import time
from bisect import bisect_right

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from jumeau import campagne_params          # noqa: E402  (fonction pure : n'installe aucun faux rclpy)

CMAP = "RdYlGn_r"
GRIS, ENCRE, ORANGE, BLEU, SARCELLE = "#9ca3af", "#111827", "#d97706", "#1d4ed8", "#0f766e"


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------------------------------------------
# Donnees
# ---------------------------------------------------------------------------------------------------------------
class Serie:
    """Echantillons de suivi d'un robot (reel ou jumeau), indexes par le temps de suivi t (s)."""

    def __init__(self):
        self.t, self.x, self.y, self.phi, self.xr, self.yr, self.e = [], [], [], [], [], [], []
        self.phir = []

    def add(self, t, x, y, phi, xr, yr, e, phir=0.0):
        self.t.append(t); self.x.append(x); self.y.append(y); self.phi.append(phi)
        self.xr.append(xr); self.yr.append(yr); self.e.append(e); self.phir.append(phir)


def lire_csv(chemin):
    """Log du noeud (ou du jumeau) -> (Serie du suivi, pose initiale du robot)."""
    toutes = list(csv.DictReader(open(chemin)))
    if not toutes:
        raise SystemExit(f"{chemin} : fichier vide")
    r0 = toutes[0]
    pose0 = (float(r0["x"]), float(r0["y"]), float(r0["phi"]))
    rows = [r for r in toutes if r["state"] == "TRACK"]
    if len(rows) < 20:
        raise SystemExit(f"{chemin} : moins de 20 lignes de suivi (essai interrompu ?)")
    t0 = float(rows[0]["t"])
    s = Serie()
    for r in rows:
        s.add(float(r["t"]) - t0, float(r["x"]), float(r["y"]), float(r["phi"]), float(r["xr"]), float(r["yr"]),
              1000.0 * math.hypot(float(r["xe"]), float(r["ye"])), float(r["phir"]))
    return s, pose0


def periode_et_chemin(s):
    """Une periode de la trajectoire de reference (premier retour au point et au cap de depart), d'apres le log."""
    n = len(s.t)
    d = lambda i: math.hypot(s.xr[i] - s.xr[0], s.yr[i] - s.yr[0])
    for i in range(20, n - 1):
        if d(i) < 0.008 and abs(wrap(s.phir[i] - s.phir[0])) < 0.2 and d(i) <= d(i - 1) and d(i) <= d(i + 1):
            return s.t[i], np.column_stack([s.xr[:i], s.yr[:i]])
    return s.t[-1] + (s.t[1] - s.t[0]), np.column_stack([s.xr, s.yr])


def pert_depuis_params(p):
    """Dictionnaire de parametres du noeud -> description de la perturbation."""
    d = dict(w_bias=float(p.get("pert_w_bias", 0.0)), v_bias=float(p.get("pert_v_bias", 0.0)),
             w_gain=float(p.get("pert_w_gain", 1.0)), v_gain=float(p.get("pert_v_gain", 1.0)))
    d["actif"] = (d["w_bias"], d["v_bias"], d["w_gain"], d["v_gain"]) != (0.0, 0.0, 1.0, 1.0)
    d["t0"], d["t1"] = float(p.get("pert_t0", 10.0)), float(p.get("pert_t1", 25.0))
    d["period"], d["on"] = float(p.get("pert_period", 0.0) or 0.0), float(p.get("pert_on", 0.0) or 0.0)
    if d["period"] > 0.0:
        d["on"] = min(d["on"], d["period"])
    d["cue"] = str(p.get("pert_cue", False)).lower() in ("1", "true", "yes")
    if d["cue"]:                                                     # horaire seulement signale : rien n'est applique
        d["actif"] = True
    return d


def pert_en_cours(p, t):
    """True si la perturbation decrite par p (voir pert_depuis_params / /tracking/config) agit au temps de suivi t."""
    if not p or not p.get("actif"):
        return False
    per = float(p.get("period", 0.0) or 0.0)
    t0, t1 = float(p["t0"]), float(p["t1"])
    if not (t0 <= t < t1):
        return False
    return per <= 0.0 or ((t - t0) % per) < float(p.get("on", 0.0) or 0.0)


def debuts_pert(p, duree):
    """Instants de depart des rafales d'une perturbation (une seule valeur : t0, si la fenetre est continue)."""
    t0, t1, per = float(p["t0"]), float(p["t1"]), float(p.get("period", 0.0) or 0.0)
    if per <= 0.0:
        return [t0] if t0 < min(t1, duree) else []
    out, k = [], 0
    while t0 + k * per < min(t1, duree) - 1e-9:
        out.append(t0 + k * per)
        k += 1
    return out


def vir(x, fmt="g"):
    return format(x, fmt).replace(".", ",")


def texte_pert(p):
    if not p or not p.get("actif"):
        return ""
    if p.get("cue"):
        return "a la main (souffleur)"
    parts = []
    if p.get("w_bias"):
        parts.append(f"biais de w {vir(p['w_bias'], '+g')} rad/s")
    if p.get("v_bias"):
        parts.append(f"biais de v {vir(p['v_bias'], '+g')} m/s")
    if p.get("w_gain", 1.0) != 1.0:
        parts.append(f"gain angulaire ×{vir(p['w_gain'])}")
    if p.get("v_gain", 1.0) != 1.0:
        parts.append(f"gain linéaire ×{vir(p['v_gain'])}")
    return ", ".join(parts)


LABEL_CFG = {"sans": "sans boucle interne", "ff": "inversion du modèle seule", "fntsm": "FNTSM",
             "dob": "observateur seul", "fntsm_dob": "FNTSM + observateur"}


def texte_rafales(pert):
    """« 0,4 s toutes les 4 s » si la perturbation est faite de rafales, sinon chaine vide."""
    per = float((pert or {}).get("period", 0.0) or 0.0)
    if per <= 0.0:
        return ""
    return f"rafales de {vir(float(pert.get('on', 0.0)))} s toutes les {vir(per)} s"


def titre_essai(label, pert, duree):
    t = texte_pert(pert)
    if not t:
        return f"{label} — sans perturbation"
    fin = f"à {vir(pert['t1'])} s" if pert["t1"] < duree else "à la fin"
    raf = texte_rafales(pert)
    if raf:                                                          # deux lignes : une seule serait plus large que l'arene de RViz
        return f"{label} — {t}\n{raf}, de {vir(pert['t0'])} s {fin}"
    return f"{label} — {t}, de {vir(pert['t0'])} s {fin}"


# ---------------------------------------------------------------------------------------------------------------
# Dessin
# ---------------------------------------------------------------------------------------------------------------
class Carte:
    """Une carte : trajectoire dessinee d'avance, troncons colores au passage, robot, cible, piste."""

    def __init__(self, ax, titre, cfg, couleur, norm, cmap, mesure):
        from matplotlib.collections import LineCollection
        from matplotlib.patches import Polygon
        self.ax, self.cfg, self.couleur, self.norm, self.cmap, self.mesure = ax, cfg, couleur, norm, cmap, mesure
        self.P = np.asarray(cfg["path"], float)
        self.N, self.per = len(self.P), float(cfg["periode"])
        self.W = max(5, self.N // 8)
        Pc = np.vstack([self.P, self.P[:1]])
        ax.plot(Pc[:, 0], Pc[:, 1], color=GRIS, lw=10, alpha=0.45, solid_capstyle="round", zorder=1)      # tracee d'avance
        ax.plot(Pc[:, 0], Pc[:, 1], color="#6b7280", lw=0.8, ls=(0, (4, 3)), zorder=2)
        self.lc = LineCollection(np.stack([Pc[:-1], Pc[1:]], axis=1), linewidths=6, zorder=3)
        try:
            self.lc.set_capstyle("round")
        except Exception:                                            # noqa: BLE001  (anciennes versions de matplotlib)
            pass
        self.cell = np.full(self.N, np.nan)
        self.lc.set_color(self._couleurs())
        ax.add_collection(self.lc)
        self.trail, = ax.plot([], [], color=ENCRE, lw=1.0, alpha=0.7, zorder=4)
        self.cible, = ax.plot([], [], "o", mfc="white", mec=ENCRE, ms=8, mew=1.5, zorder=6)
        self.forme = np.array([[0.032, 0.0], [-0.022, 0.022], [-0.012, 0.0], [-0.022, -0.022]])
        self.robot = Polygon(self.forme, closed=True, fc=couleur, ec=ENCRE, lw=1.2, zorder=7)
        self.robot.set_visible(False)
        ax.add_patch(self.robot)
        self.info = ax.text(0.5, 0.015, "", transform=ax.transAxes, ha="center", va="bottom", fontsize=10,
                            family="monospace", bbox=dict(fc="white", ec="#d1d5db", boxstyle="round,pad=0.3"), zorder=9)
        self.banniere = ax.text(0.5, 0.985, "", transform=ax.transAxes, ha="center", va="top", fontsize=11,
                                fontweight="bold", color="white", zorder=9,
                                bbox=dict(fc=ORANGE, ec="none", boxstyle="round,pad=0.35"))
        self.banniere.set_visible(False)
        self.attente = ax.text(0.5, 0.87, "", transform=ax.transAxes, ha="center", va="center", fontsize=11,
                               color="#374151", zorder=9)
        ax.set_title(titre, fontsize=12, color=couleur, fontweight="bold")
        ax.set_aspect("equal", adjustable="box")
        pad = 0.28
        ax.set_xlim(self.P[:, 0].min() - pad, self.P[:, 0].max() + pad)
        ax.set_ylim(self.P[:, 1].min() - pad, self.P[:, 1].max() + pad)
        ax.grid(True, color="#e5e7eb", lw=0.8)
        ax.set_axisbelow(True)
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
        self._marques_pert()
        for nom, (mx, my) in cfg.get("marques", []):
            ax.add_patch(__import__("matplotlib.patches", fromlist=["Rectangle"]).Rectangle(
                (mx - 0.04, my - 0.04), 0.08, 0.08, fc="none", ec=ORANGE, hatch="////", lw=1.5, zorder=5))
            ax.annotate(nom, (mx, my), xytext=(0, 18), textcoords="offset points", fontsize=9, color=ORANGE,
                        fontweight="bold", ha="center", zorder=8)
        self.serie = None
        self.reinit()

    def _marques_pert(self):
        p = self.cfg.get("pert") or {}
        if not p.get("actif"):
            return
        t0, t1, duree = float(p["t0"]), float(p["t1"]), float(self.cfg["duree"])
        pt = lambda t: self.P[int(((t % self.per) / self.per) * self.N) % self.N]
        a = pt(t0)
        if float(p.get("period", 0.0) or 0.0) > 0.0:                 # rafales : un losange par rafale, le premier est annote
            debuts = debuts_pert(p, duree)
            for tk in debuts:
                self.ax.plot(*pt(tk), marker="D", ms=7, color=ORANGE, mec=ENCRE, mew=0.8, ls="", zorder=8)
            self.ax.annotate(f"{len(debuts)} rafales de {vir(float(p['on']))} s,\nune toutes les {vir(float(p['period']))} s", a,
                             xytext=(10, -30), textcoords="offset points", fontsize=9, color=ORANGE, fontweight="bold", zorder=8)
            return
        if t1 - t0 < 3.0:                                            # choc : un seul marqueur pour tout l'evenement
            self.ax.plot(*a, marker="D", ms=11, color=ORANGE, mec=ENCRE, mew=1.0, ls="", zorder=8)
            self.ax.annotate(f"choc de {vir(t1 - t0)} s\n(à t = {vir(t0)} s)", a, xytext=(0, -34), textcoords="offset points",
                             fontsize=9, color=ORANGE, fontweight="bold", ha="center", zorder=8)
            return
        self.ax.plot(*a, marker=">", ms=13, color=ORANGE, mec=ENCRE, mew=1.0, ls="", zorder=8)
        self.ax.annotate("début de la\nperturbation", a, xytext=(10, -26), textcoords="offset points", fontsize=9,
                         color=ORANGE, fontweight="bold", zorder=8)
        if t1 < duree:
            b = pt(t1)
            self.ax.plot(*b, marker="s", ms=10, color=ORANGE, mec=ENCRE, mew=1.0, ls="", zorder=8)
            self.ax.annotate("fin", b, xytext=(8, 6), textcoords="offset points", fontsize=9, color=ORANGE,
                             fontweight="bold", zorder=8)
            if t1 - t0 < self.per:                                   # arc concerne (une fraction de tour)
                i0, i1 = int(((t0 % self.per) / self.per) * self.N), int(((t1 % self.per) / self.per) * self.N)
                idx = [(i0 + q) % self.N for q in range(((i1 - i0) % self.N) + 1)]
                self.ax.plot(self.P[idx, 0], self.P[idx, 1], color=ORANGE, lw=14, alpha=0.22, solid_capstyle="round", zorder=1)

    def reinit(self):
        self.ptr, self.tour, self.last = 0, 0, None
        self.cell[:] = np.nan
        self.vals = []
        self.lc.set_color(self._couleurs())

    def set_serie(self, serie):
        self.serie = serie
        self.reinit()

    def _couleurs(self):
        c = self.cmap(self.norm(np.nan_to_num(self.cell, nan=0.0)))
        c[np.isnan(self.cell), 3] = 0.0
        return c

    def _ecart(self, idx, x, y):
        """Distance (m) du point a la trajectoire, sur les troncons voisins de la reference."""
        A, B = self.P[idx], self.P[(idx + 1) % self.N]
        AB, AP = B - A, np.array([x, y]) - A
        u = np.clip((AP * AB).sum(1) / np.maximum((AB * AB).sum(1), 1e-12), 0.0, 1.0)
        return float(np.min(np.hypot(*(AP - u[:, None] * AB).T)))

    def _echantillon(self, i):
        s = self.serie
        tour = int(s.t[i] // self.per)
        if tour != self.tour:                                        # nouveau tour : la trajectoire redevient grise
            self.cell[:] = np.nan
            self.tour, self.last = tour, None
        k = int(((s.t[i] % self.per) / self.per) * self.N) % self.N
        idx = (k + np.arange(-self.W, self.W + 1)) % self.N
        j = int(idx[np.argmin((self.P[idx, 0] - s.x[i]) ** 2 + (self.P[idx, 1] - s.y[i]) ** 2)])
        val = 1000.0 * self._ecart(idx, s.x[i], s.y[i]) if self.mesure == "ecart" else s.e[i]
        if self.last is None or j == self.last:
            cells = [j]
        else:
            d = (j - self.last) % self.N
            cells = [(self.last + q) % self.N for q in range(1, d + 1)] if d <= self.W else [j]
        self.cell[cells] = val
        self.last = j
        self.vals.append(val)

    def montre_robot(self, x, y, phi, pert):
        c, s_ = math.cos(phi), math.sin(phi)
        self.robot.set_xy(self.forme @ np.array([[c, s_], [-s_, c]]) + [x, y])
        self.robot.set_facecolor(ORANGE if pert else self.couleur)
        self.robot.set_visible(True)

    def avance(self, t_now):
        s = self.serie
        if s is None or not s.t:
            return
        n = bisect_right(s.t, t_now)
        for i in range(self.ptr, n):
            self._echantillon(i)
        self.ptr = max(self.ptr, n)
        if n == 0:
            return
        i = n - 1
        self.lc.set_color(self._couleurs())
        self.trail.set_data(s.x[:n], s.y[:n])
        self.cible.set_data([s.xr[i]], [s.yr[i]])
        p = self.cfg.get("pert") or {}
        pert = pert_en_cours(p, s.t[i])
        self.montre_robot(s.x[i], s.y[i], s.phi[i], pert)
        self.info.set_text(f"t = {s.t[i]:5.1f} s   tour {self.tour + 1}   erreur {s.e[i]:5.1f} mm")
        self.banniere.set_text(("RAFALE A APPLIQUER" if p.get("cue") else "PERTURBATION ACTIVE") + (f" : {texte_pert(p)}" if texte_pert(p) and not p.get("cue") else ""))
        self.banniere.set_visible(pert)
        self.attente.set_text("")


class Vue:
    """Figure complete : 1 ou 2 cartes et la frise d'erreur. panneaux : liste de dict(titre, couleur, style)."""

    def __init__(self, plt, fig, cfg, panneaux, mesure, echelle, titre):
        from matplotlib.cm import ScalarMappable
        from matplotlib.colors import Normalize
        self.cfg, self.mesure = cfg, mesure
        self.norm = Normalize(0.0, echelle)
        gs = fig.add_gridspec(2, len(panneaux), height_ratios=[3.3, 1.15])
        self.cartes = [Carte(fig.add_subplot(gs[0, c]), p["titre"], cfg, p["couleur"], self.norm, plt.get_cmap(CMAP), mesure)
                       for c, p in enumerate(panneaux)]
        cb = fig.colorbar(ScalarMappable(norm=self.norm, cmap=plt.get_cmap(CMAP)), ax=[c.ax for c in self.cartes],
                          location="right", shrink=0.8, pad=0.02)
        cb.set_label("erreur de position (mm)" if mesure == "erreur" else "écart à la trajectoire (mm)")
        self.axt = fig.add_subplot(gs[1, :])
        self.lignes = [self.axt.plot([], [], color=p["couleur"], ls=p.get("style", "-"), lw=1.8, label=p["titre"])[0]
                       for p in panneaux]
        pt = cfg.get("pert") or {}
        if pt.get("actif"):
            if float(pt.get("period", 0.0) or 0.0) > 0.0:                    # rafales : une bande par rafale
                for k, tk in enumerate(debuts_pert(pt, float(cfg["duree"]))):
                    self.axt.axvspan(tk, min(tk + float(pt["on"]), float(cfg["duree"])), color=ORANGE, alpha=0.3,
                                     label="perturbation (rafales)" if k == 0 else None, lw=0)
            else:
                self.axt.axvspan(float(pt["t0"]), min(float(pt["t1"]), float(cfg["duree"])), color=ORANGE, alpha=0.2,
                                 label="perturbation", lw=0)
        self.curseur = self.axt.axvline(0.0, color=ENCRE, lw=1.0)
        self.axt.set_xlim(0.0, float(cfg["duree"]))
        self.axt.set_ylim(0.0, echelle * 1.2)
        self.axt.set_xlabel("temps de suivi (s)")
        self.axt.set_ylabel("erreur (mm)" if mesure == "erreur" else "écart (mm)")
        self.axt.grid(True, color="#e5e7eb", lw=0.8)
        self.axt.legend(loc="upper right", fontsize=9, ncol=3, frameon=False)
        self.echelle = echelle
        fig.suptitle(titre, fontsize=13)

    def fige(self, fig):
        """Gele la mise en page apres un premier dessin : constrained_layout recalcule tout a chaque image (lent)."""
        fig.canvas.draw()
        try:
            fig.set_layout_engine("none")                              # matplotlib >= 3.6
        except AttributeError:
            fig.set_constrained_layout(False)

    def maj(self, t_now):
        top = self.echelle * 1.2
        for c, ln in zip(self.cartes, self.lignes):
            c.avance(t_now)
            if c.serie is not None and c.vals:
                ln.set_data(c.serie.t[:len(c.vals)], c.vals)
                top = max(top, 1.1 * max(c.vals))
        self.axt.set_ylim(0.0, top)
        self.curseur.set_xdata([t_now, t_now])


# ---------------------------------------------------------------------------------------------------------------
# Jumeau numerique (sous-processus : jumeau.py installe un faux rclpy, il ne doit pas tourner dans ce processus)
# ---------------------------------------------------------------------------------------------------------------
def lancer_jumeau(sortie, params=None, campagne=None, pose0=None):
    cmd = [sys.executable, os.path.join(HERE, "jumeau.py"), "--out", sortie]
    if pose0 is not None:
        cmd += ["--pose0=" + ",".join(f"{v:.5f}" for v in pose0)]          # "=" : x ou y peut etre negatif
    if campagne:
        cmd += ["--campagne", campagne]
    if params:
        fd, cfg = tempfile.mkstemp(suffix=".json")
        with os.fdopen(fd, "w") as f:
            json.dump(params, f)
        cmd += ["--config", cfg]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=300)
    if r.returncode != 0:
        raise RuntimeError("jumeau.py a echoue : " + (r.stderr or r.stdout)[-600:])
    return sortie


def choisir_backend(hors_ecran):
    import matplotlib
    if hors_ecran:
        matplotlib.use("Agg")
        return
    last = None
    for b in ("TkAgg", "QtAgg", "Qt5Agg", "GTK3Agg"):
        try:
            matplotlib.use(b, force=True)
            import matplotlib.pyplot as plt
            plt.close(plt.figure())
            return
        except Exception as ex:                                       # noqa: BLE001
            last = ex
    raise SystemExit(f"aucun affichage graphique disponible ({last}). Installer python3-tk ou utiliser --gif / --png.")


def parse_marques(liste, pose):
    """--marque nom:x,y  (x, y dans le repere du robot a son depart) -> positions dans le repere odom."""
    out = []
    x0, y0, ph = pose
    for m in liste or []:
        nom, xy = m.split(":")
        mx, my = [float(v) for v in xy.replace(";", ",").split(",")]
        out.append((nom, (x0 + math.cos(ph) * mx - math.sin(ph) * my, y0 + math.sin(ph) * mx + math.cos(ph) * my)))
    return out


# ---------------------------------------------------------------------------------------------------------------
# Modes : rejeu / previsualisation (donnees completes, connues d'avance)
# ---------------------------------------------------------------------------------------------------------------
def mode_fichiers(a, ros_params):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    reel = jum = None
    params = None
    if a.rejouer:
        reel, pose0 = lire_csv(a.rejouer)
        base = os.path.basename(a.rejouer)
        nom = base[:-4]
        try:
            if a.campagne:                                             # log a un nom libre (essai1.csv) : cas:config donnes a la main
                cas, cfg_, *forme = a.campagne.split(":")              # cas:config[:cercle|huit]
            else:
                cas, cfg_, rep = nom.split("__")
                forme = []
            params = campagne_params(cas, cfg_, *forme)
            camp = ":".join([cas, cfg_] + forme)
        except (ValueError, SystemExit):
            params, camp = None, None
        titre = nom
    else:                                                              # previsualisation : jumeau seul
        pose0 = tuple(float(v) for v in a.pose0.split(",")) if a.pose0 else (0.0, 0.0, 0.0)
        params, camp = dict(ros_params), a.campagne
        if camp:
            params = {**campagne_params(*camp.split(":")), **params}
        titre = f"Prévisualisation : {camp or 'paramètres du nœud'}"
    if a.jumeau_csv:
        jum, _ = lire_csv(a.jumeau_csv)
    elif a.jumeau or a.previsu:
        if not params:
            raise SystemExit("jumeau : paramètres inconnus (nom de log hors format cas__config__bloc.csv) ; "
                             "utiliser --campagne cas:config ou --ros-args -p ...")
        out = os.path.join(tempfile.gettempdir(), "jumeau_vue.csv")
        print("calcul du jumeau numérique ...", flush=True)
        lancer_jumeau(out, params=params, pose0=pose0)
        jum, _ = lire_csv(out)
    ref = reel or jum
    per, path = periode_et_chemin(ref)
    cfg = dict(path=path, periode=per, duree=max(s.t[-1] for s in (reel, jum) if s), pert=pert_depuis_params(params or {}),
               marques=parse_marques(a.marque, pose0))
    if a.periode:
        cfg["periode"] = a.periode
    if params:
        lab = LABEL_CFG.get(str(params.get("inner_loop", "none")).replace("none", "sans"), str(params.get("inner_loop", "")))
        titre = titre_essai(lab, cfg["pert"], cfg["duree"]) + (f"   [{os.path.basename(a.rejouer)[:-4]}]" if a.rejouer else "")
    panneaux, series = [], []
    if jum is not None:
        panneaux.append(dict(titre="Jumeau numérique (simulation identifiée)", couleur=SARCELLE, style="--"))
        series.append(jum)
    if reel is not None:
        panneaux.append(dict(titre="Robot réel", couleur=BLEU, style="-"))
        series.append(reel)
    choisir_backend(bool(a.gif or a.mp4 or a.png))
    fig = plt.figure(figsize=(6.4 * len(panneaux) + 1.2, 7.6), constrained_layout=True)
    vue = Vue(plt, fig, cfg, panneaux, a.mesure, a.echelle, titre)
    for c, s in zip(vue.cartes, series):
        c.set_serie(s)
    vue.fige(fig)
    duree = cfg["duree"]
    if a.png:
        t = min(a.instant if a.instant is not None else duree, duree)
        vue.maj(t)
        fig.savefig(a.png, dpi=130)
        print("image :", a.png)
        return
    if a.gif or a.mp4:
        fps = a.fps
        n = int(duree * fps / a.vitesse) + 1
        anim = FuncAnimation(fig, lambda i: vue.maj(min(i * a.vitesse / fps, duree)), frames=n, interval=1000 / fps)
        if a.gif:
            anim.save(a.gif, writer="pillow", fps=fps, dpi=90)
            print("GIF :", a.gif)
        if a.mp4:
            anim.save(a.mp4, writer="ffmpeg", fps=fps, dpi=110)
            print("MP4 :", a.mp4)
        return
    etat = dict(t=0.0, last=time.monotonic(), pause=False)

    def image(_):
        now = time.monotonic()
        if not etat["pause"]:
            etat["t"] = min(etat["t"] + (now - etat["last"]) * a.vitesse, duree)
        etat["last"] = now
        vue.maj(etat["t"])

    fig.canvas.mpl_connect("key_press_event", lambda e: etat.update(pause=not etat["pause"]) if e.key == " " else None)
    anim = FuncAnimation(fig, image, interval=50, cache_frame_data=False)           # noqa: F841 (garder la reference)
    plt.show()


# ---------------------------------------------------------------------------------------------------------------
# Mode temps reel (topics du noeud lance avec -p viz:=true)
# ---------------------------------------------------------------------------------------------------------------
class Direct:
    def __init__(self, a):
        self.a, self.q = a, queue.Queue()
        self.vue = self.reel = self.cfg = None
        self.t_now, self.t_dernier = 0.0, None
        self.twin_carte = None

    # --- reception (fils de rclpy) : on ne fait que mettre en file ---
    def cb_config(self, msg):
        self.q.put(("cfg", json.loads(msg.data)))

    def cb_etat(self, msg):
        self.q.put(("st", json.loads(msg.data)))

    def demarrer_ros(self):
        import rclpy
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from std_msgs.msg import String
        rclpy.init()
        self.node = rclpy.create_node("live_view")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.node.create_subscription(String, "/tracking/config", self.cb_config, qos)
        self.node.create_subscription(String, "/tracking/state", self.cb_etat, 10)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()
        self.rclpy = rclpy

    def arreter_ros(self):
        try:
            self.node.destroy_node()
            self.rclpy.try_shutdown()
        except Exception:                                              # noqa: BLE001
            pass

    # --- traitement (fil de l'affichage) ---
    def nouvelle_config(self, cfg):
        a = self.a
        p = cfg.get("pert", {})
        c = dict(path=cfg["path"], periode=cfg["periode"], duree=cfg["duree"], pert=dict(p),
                 marques=parse_marques(a.marque, cfg["start"]))
        panneaux = []
        if a.jumeau:
            panneaux.append(dict(titre="Jumeau numérique (simulation identifiée)", couleur=SARCELLE, style="--"))
        panneaux.append(dict(titre="Robot réel", couleur=BLEU, style="-"))
        self.fig.clf()
        pr = cfg["params"]
        il = str(pr.get("inner_loop", "none")).replace("none", "sans")
        titre = titre_essai(LABEL_CFG.get(il, il), p, cfg["duree"])
        self.fig.set_layout_engine("constrained") if hasattr(self.fig, "set_layout_engine") else self.fig.set_constrained_layout(True)
        self.vue = Vue(self.plt, self.fig, c, panneaux, a.mesure, a.echelle, titre)
        self.vue.fige(self.fig)
        self.reel = Serie()
        self.vue.cartes[-1].set_serie(self.reel)
        self.vue.cartes[-1].attente.set_text("approche ...")
        self.t_now, self.t_dernier, self.cfg = 0.0, None, cfg
        if a.jumeau:
            self.twin_carte = self.vue.cartes[0]
            self.twin_carte.attente.set_text("calcul du jumeau ...")
            threading.Thread(target=self._jumeau, args=(cfg,), daemon=True).start()

    def _jumeau(self, cfg):
        try:
            out = os.path.join(tempfile.gettempdir(), "jumeau_direct.csv")
            lancer_jumeau(out, params=cfg["params"], pose0=cfg["pose0"])
            s, _ = lire_csv(out)
            self.q.put(("jum", s))
        except Exception as ex:                                        # noqa: BLE001
            self.q.put(("jumerr", str(ex)))

    def nouvel_etat(self, d):
        if self.vue is None:
            return
        carte = self.vue.cartes[-1]
        if d.get("st") == "TRACK" and d.get("ts", -1) >= 0 and d.get("xe") is not None:
            self.reel.add(d["ts"], d["x"], d["y"], d["phi"], d["xr"], d["yr"], 1000.0 * math.hypot(d["xe"], d["ye"]))
            self.t_now, self.t_dernier = d["ts"], time.monotonic()
        else:
            carte.montre_robot(d["x"], d["y"], d["phi"], False)
            carte.attente.set_text(f"approche : {d.get('st', '')}")

    def image(self, _):
        n = 0
        while n < 400:                                                 # vide la file
            n += 1
            try:
                kind, d = self.q.get_nowait()
            except queue.Empty:
                break
            if kind == "cfg":
                self.nouvelle_config(d)
            elif kind == "st":
                self.nouvel_etat(d)
            elif kind == "jum" and self.twin_carte is not None:
                self.twin_carte.set_serie(d)
                self.twin_carte.attente.set_text("")
            elif kind == "jumerr" and self.twin_carte is not None:
                self.twin_carte.attente.set_text("jumeau indisponible :\n" + d[-200:])
        if self.vue is None:
            return
        self.vue.maj(self.t_now)
        if self.t_dernier is not None and time.monotonic() - self.t_dernier > 1.5 and self.reel.t:
            self.vue.cartes[-1].attente.set_text("essai terminé ou interrompu")

    def lancer(self):
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
        choisir_backend(False)
        self.plt = plt
        self.fig = plt.figure(figsize=(13.5, 7.6), constrained_layout=True)
        self.fig.text(0.5, 0.5, "En attente du nœud de suivi...\n(lancer tracking_node.py avec  -p viz:=true)",
                      ha="center", va="center", fontsize=14, color="#6b7280")
        self.demarrer_ros()
        anim = FuncAnimation(self.fig, self.image, interval=50, cache_frame_data=False)    # noqa: F841
        try:
            plt.show()
        finally:
            self.arreter_ros()


def main():
    argv = sys.argv[1:]
    ros = []
    if "--ros-args" in argv:
        i = argv.index("--ros-args")
        argv, ros = argv[:i], argv[i + 1:]
    ros_params = {}
    j = 0
    while j < len(ros):
        if ros[j] == "-p" and j + 1 < len(ros) and ":=" in ros[j + 1]:
            k, v = ros[j + 1].split(":=", 1)
            ros_params[k] = v
            j += 2
        else:
            raise SystemExit(f"argument inattendu apres --ros-args : {ros[j]}")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--reel", action="store_true", help="temps reel : topics /tracking/* du noeud lance avec viz:=true")
    g.add_argument("--rejouer", metavar="LOG.csv", help="rejoue un log du robot")
    g.add_argument("--previsu", action="store_true", help="jumeau seul, avant l'essai (--campagne cas:config ou --ros-args -p ...)")
    ap.add_argument("--jumeau", action="store_true", help="ajoute le jumeau numerique a cote du robot reel")
    ap.add_argument("--jumeau-csv", help="log d'un jumeau deja calcule (jumeau.py --out ...)")
    ap.add_argument("--campagne", help="cas:config[:forme] (previsu), ex. gain_w:fntsm_dob ou chocs_w:fntsm_dob:huit")
    ap.add_argument("--pose0", help="x,y,phi du robot au depart (previsu)")
    ap.add_argument("--mesure", choices=["erreur", "ecart"], default="erreur",
                    help="erreur : position vs point de reference mobile ; ecart : distance a la trajectoire")
    ap.add_argument("--echelle", type=float, default=30.0, help="erreur (mm) = rouge (defaut 30)")
    ap.add_argument("--vitesse", type=float, default=1.0, help="vitesse de lecture (rejeu, previsu)")
    ap.add_argument("--periode", type=float, default=None, help="periode de la trajectoire (s), si la detection echoue")
    ap.add_argument("--marque", action="append", help="nom:x,y (repere du robot au depart), ex. tapis:0.30,0.30")
    ap.add_argument("--gif"), ap.add_argument("--mp4"), ap.add_argument("--png")
    ap.add_argument("--instant", type=float, default=None, help="instant (s de suivi) de l'image fixe --png")
    ap.add_argument("--fps", type=int, default=10, help="images par seconde des fichiers GIF / MP4")
    a = ap.parse_args(argv)
    if a.reel:
        Direct(a).lancer()
    else:
        mode_fichiers(a, ros_params)


if __name__ == "__main__":
    main()

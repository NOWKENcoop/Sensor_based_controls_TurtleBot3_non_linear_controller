#!/usr/bin/env python3
"""
rviz_suivi.py - le TurtleBot3 Burger REEL dans RViz2 : trajectoire bleue, trace rouge dessinee derriere lui en temps reel.

Ce que l'on voit dans RViz (repere "map" : centre du parcours = origine, arene jaune comme sur la maquette) :
  - le TurtleBot3 Burger, SANS le lidar, a la pose REELLE du robot : en temps reel c'est l'affichage RobotModel de RViz
    (TF du vrai robot, description du paquet turtlebot3_description publiee ici sans le lien visible du lidar) ; en
    repetition sans robot (--previsu, --rejouer) ce sont les memes maillages dessines par des marqueurs ;
  - la TRAJECTOIRE en BLEU, definie au lancement du noeud de suivi, avant que le robot parte ;
  - une TRACE ROUGE qui se dessine derriere le robot au fur et a mesure qu'il se deplace (comme un bac de peinture
    accroche a l'arriere) : aucune peinture tant que le robot ne bouge pas, jamais sur un troncon qu'il n'a pas parcouru ;
  - la PERTURBATION : poteaux orange fins (a boule = debut, a cube = fin, boule plus grosse = choc court), arc orange sous la
    trajectoire, anneau orange autour du robot tant qu'elle agit, et son texte (« gain angulaire x0,8 », ...) ;
  - l'etat en direct (temps de suivi, erreur de position en mm) et le titre de l'essai.

Rien n'est commande ici : le script ne fait que LIRE /tracking/config et /tracking/state (noeud lance avec viz:=true) et
publier des marqueurs (/suivi/markers) et la transformation fixe map -> odom (/tf_static). Seule exception, et seulement si
vous la demandez avec --depart : un message /tracking/go (depart du noeud lance avec wait_go:=true).

Usage (chaque terminal : source ~/projet_fntsm/env.sh ; cd ~/projet_fntsm/src/tb3_fntsm/scripts)
  Terminal 1 :  python3 rviz_suivi.py                 # ouvre RViz2 et attend le noeud de suivi (a lancer avant ou apres)
  Terminal 2 :  la commande habituelle du noeud, avec en plus  -p viz:=true
Depart sur signal (presentation) :
  Terminal 1 :  python3 rviz_suivi.py --depart        # ... puis Entree quand la scene est prete
  Terminal 2 :  commande du noeud avec  -p viz:=true -p wait_go:=true
Repetition sans robot :
  python3 rviz_suivi.py --rejouer essai1.csv --campagne gain_w:fntsm_dob         # rejoue un log du robot
  python3 rviz_suivi.py --rejouer v2_huit/loin10_chocs__sans__01.csv --ros-args -p traj:=eight -p inner_loop:=none -p pert_w_bias:=1.0 -p pert_t0:=12.0 -p pert_t1:=1000.0 -p pert_period:=4.0 -p pert_on:=1.0
                                                                                 # rejeu d'un cas inconnu du jumeau : la perturbation vient des -p
  python3 rviz_suivi.py --previsu --campagne gain_w:fntsm_dob                    # jumeau numerique a la place du robot
Film propre d'un rejeu : python3 rviz_suivi.py --echelle 2 --attendre --rejouer LOG.csv ... ; lancer l'enregistrement d'ecran, Entree, arreter a « fin du rejeu ».
Options : --echelle 2 (trajectoire agrandie, voir ECHELLE de run_campagne.sh : arene, camera, traits et textes suivent), --fin 0.3 (facteur sur toutes les largeurs de traits ; 1 = version 5), --sans-rviz (RViz deja ouvert), --avec-lidar, --urdf FICHIER, --diag-modele, --robotmodel, --arene 1.6, --vue incline|haut, --largeur 0.018 (trajectoire),
          --largeur-trace 0.007 (trace rouge, plus fine que la bande bleue : elle se dessine DANS la bande, on voit l'ecart),
          --marque tapis:0.30,0.30, --vitesse 2 / --boucle (rejeu, previsu), --espace _ , --taille-texte 1
Fichier de configuration RViz : suivi.rviz (reecrit a chaque lancement ; --ecrire-config FICHIER pour le seul ecrire).
"""
import argparse
import csv
import json
import math
import os
import queue
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET
from bisect import bisect_right

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from live_view import (Serie, lire_csv, periode_et_chemin, pert_depuis_params, texte_pert, vir,   # noqa: E402
                       titre_essai, LABEL_CFG, lancer_jumeau, parse_marques, pert_en_cours, debuts_pert, texte_rafales)
from jumeau import campagne_params                                                                 # noqa: E402

BLEU = (0.05, 0.36, 1.0, 1.0)
ROUGE = (0.93, 0.10, 0.10, 1.0)
JAUNE = (1.0, 0.78, 0.0, 1.0)
ORANGE = (1.0, 0.50, 0.0, 1.0)
VERT = (0.10, 0.70, 0.25, 1.0)
ENCRE = (0.07, 0.09, 0.15, 1.0)
VERT_FONCE = (0.05, 0.50, 0.20, 1.0)
BLEU_HALO = (0.35, 0.60, 1.0, 0.28)
BLEU_CLAIR = (0.85, 0.93, 1.0, 0.95)
ROUGE_BORD = (0.50, 0.04, 0.06, 1.0)
ROUGE_FRAIS = (1.0, 0.36, 0.22, 1.0)
SOL = (0.97, 0.97, 0.985, 1.0)
# Epaisseurs (m). Les lignes d'un marqueur RViz sont des rubans tournes vers la camera : plus ils sont larges, plus ils
# "plongent" dans le sol quand la camera est inclinee. Fin = net, sans effet de bord.
LARGEUR_BLEU = 0.018            # bande de la trajectoire de reference
LARGEUR_ROUGE = 0.007           # trace du robot : plus fine que la bande, donc dessinee DANS la bande (l'ecart se voit)
FIN_DEFAUT = 0.3                # version 7 (10/12) : traits encore plus fins (remarque de l'encadrant : le depart est toujours eloigne, l'ecart doit se voir) ; version 6 : 0,5 ; version 5 : 1
LISERE_ROUGE = 0.003            # liseré sombre : largeur de la trace + 3 mm (1,5 mm de chaque cote)
LARGEUR_ARENE = 0.008
NOIR, BLANC = (0.08, 0.08, 0.10, 1.0), (0.97, 0.97, 0.97, 1.0)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def canon(depart, x, y, phi=0.0):
    """Repere odom du robot -> repere canonique (origine au depart de la trajectoire, axe x = cap de depart)."""
    sx, sy, sp = depart
    c, s = math.cos(sp), math.sin(sp)
    dx, dy = x - sx, y - sy
    return c * dx + s * dy, -s * dx + c * dy, wrap(phi - sp)


# ---------------------------------------------------------------------------------------------------------------
# Transformations 4x4 (URDF : R = Rz(lacet) Ry(tangage) Rx(roulis))
# ---------------------------------------------------------------------------------------------------------------
def mat_rpy(x, y, z, r, p, w):
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    R = np.array([[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr],
                  [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr],
                  [-sp, cp * sr, cp * cr]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, (x, y, z)
    return T


def mat_lacet(x, y, phi):
    return mat_rpy(x, y, 0.0, 0.0, 0.0, phi)


def quat_mat(T):
    """Matrice 4x4 -> (x, y, z, w)."""
    R = T[:3, :3]
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return (0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    if R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return ((R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s)


def pose_de(T):
    q = quat_mat(T)
    return (float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), *[float(v) for v in q])


def quat_lacet(phi):
    return (0.0, 0.0, math.sin(phi / 2.0), math.cos(phi / 2.0))


# ---------------------------------------------------------------------------------------------------------------
# Modele du robot : pieces visuelles du TurtleBot3 Burger, lues dans l'URDF installe (sans le lidar)
# ---------------------------------------------------------------------------------------------------------------
URDF_BURGER = os.path.join("turtlebot3_description", "urdf", "turtlebot3_burger.urdf")


def candidats_urdf(extra=None):
    """Emplacements possibles de l'URDF du Burger : option --urdf, index ament, AMENT_PREFIX_PATH, ~/turtlebot3_ws, /opt/ros."""
    c = [extra] if extra else []
    try:
        from ament_index_python.packages import get_package_share_directory
        c.append(os.path.join(get_package_share_directory("turtlebot3_description"), "urdf", "turtlebot3_burger.urdf"))
    except Exception:                                                  # noqa: BLE001
        pass
    for pref in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if pref:
            c.append(os.path.join(pref, "share", URDF_BURGER))
    c.append(os.path.expanduser(os.path.join("~/turtlebot3_ws/install/turtlebot3_description/share", URDF_BURGER)))
    c.append(os.path.join("/opt/ros/humble/share", URDF_BURGER))
    vus = []
    for p in c:
        if p not in vus:
            vus.append(p)
    return vus


def trouver_urdf(extra=None):
    for p in candidats_urdf(extra):
        if os.path.isfile(p):
            return p
    return None


def _floats(txt, n, defaut):
    try:
        v = [float(t) for t in (txt or "").split()]
        return v if len(v) == n else list(defaut)
    except ValueError:
        return list(defaut)


def _origine(el):
    o = el.find("origin") if el is not None else None
    if o is None:
        return np.eye(4)
    xyz, rpy = _floats(o.get("xyz"), 3, (0, 0, 0)), _floats(o.get("rpy"), 3, (0, 0, 0))
    return mat_rpy(*xyz, *rpy)


def _racine_urdf(chemin, prefixe=""):
    """Arbre XML de l'URDF. Deux particularites du URDF de turtlebot3_description (verifiees sur le PC du labo, 03/12) :
    les noms de liens sont ecrits '${namespace}base_link' (modele : turtlebot3_bringup remplace ${namespace} par le
    prefixe, vide par defaut), et on retire les espaces de noms XML eventuels."""
    texte = open(chemin, encoding="utf-8").read().replace("${namespace}", prefixe)
    root = ET.fromstring(texte)
    for el in root.iter():
        if isinstance(el.tag, str) and "}" in el.tag:
            el.tag = el.tag.split("}", 1)[1]
    return root


def _est_lidar(lien, exclure):
    """Le lien est-il le lidar ? Par son nom (base_scan) ou par son maillage (meshes/sensors/lds.stl)."""
    if lien.get("name") in exclure:
        return True
    return any("lds" in (m.get("filename") or "") or "/sensors/" in (m.get("filename") or "") for m in lien.findall("visual/geometry/mesh"))


def diagnostic_urdf(chemin):
    """Resume de ce que contient l'URDF (pour comprendre un echec de lecture)."""
    root = _racine_urdf(chemin)
    liens = [lk.get("name") for lk in root.findall("link")]
    joints = [(j.find("parent").get("link") if j.find("parent") is not None else "?",
               j.find("child").get("link") if j.find("child") is not None else "?") for j in root.findall("joint")]
    visuels = [(lk.get("name"), (v.find("geometry/mesh").get("filename") if v.find("geometry/mesh") is not None else
                                 (v.find("geometry")[0].tag if v.find("geometry") is not None and len(v.find("geometry")) else "?")))
               for lk in root.findall("link") for v in lk.findall("visual")]
    return dict(racine=root.tag, liens=liens, joints=joints, visuels=visuels)


def urdf_sans_lidar(chemin, exclure=("base_scan",)):
    """-> (texte URDF, nombre d'elements retires) : l'URDF du robot dont le lien du lidar n'a plus ni forme visible ni collision."""
    root = _racine_urdf(chemin)
    n = 0
    for lk in root.findall("link"):
        if _est_lidar(lk, exclure):
            for tag in ("visual", "collision"):
                for el in lk.findall(tag):
                    lk.remove(el)
                    n += 1
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode"), n


def lire_urdf(chemin, exclure=("base_scan",), racine="base_footprint"):
    """-> liste de pieces {nom, type: MESH, mesh, echelle, T (depuis base_footprint), rgba}. Le lidar (base_scan) est exclu."""
    root = _racine_urdf(chemin)
    mats = {}
    for m in root.findall("material"):
        c = m.find("color")
        if c is not None and m.get("name"):
            mats[m.get("name")] = tuple(_floats(c.get("rgba"), 4, (0.3, 0.3, 0.3, 1.0)))
    liens = [lk.get("name") for lk in root.findall("link")]
    voisins = {}
    for j in root.findall("joint"):
        p, c = j.find("parent"), j.find("child")
        if p is not None and c is not None:
            o = _origine(j)
            voisins.setdefault(p.get("link"), []).append((c.get("link"), o))
            voisins.setdefault(c.get("link"), []).append((p.get("link"), np.linalg.inv(o)))      # joint lu a l'envers : pas de piece perdue
    if racine not in liens:
        racine = liens[0] if liens else racine
    T = {racine: np.eye(4)}
    pile = [racine]
    while pile:
        p = pile.pop()
        for c, o in voisins.get(p, []):
            if c not in T:
                T[c] = T[p] @ o
                pile.append(c)
    pieces = []
    for lk in root.findall("link"):
        nom = lk.get("name")
        if (exclure and _est_lidar(lk, exclure)) or nom not in T:
            continue
        for k, v in enumerate(lk.findall("visual")):
            mesh = v.find("geometry/mesh")
            if mesh is None or not mesh.get("filename"):
                continue
            mat = v.find("material")
            rgba = None
            if mat is not None:
                c = mat.find("color")
                rgba = tuple(_floats(c.get("rgba"), 4, (0.3, 0.3, 0.3, 1.0))) if c is not None else mats.get(mat.get("name"))
            pieces.append(dict(nom=f"{nom}_{k}", type="MESH", mesh=mesh.get("filename"),
                               echelle=tuple(_floats(mesh.get("scale"), 3, (1, 1, 1))),
                               T=T[nom] @ _origine(v), rgba=rgba or (0.3, 0.3, 0.3, 1.0)))
    return pieces


def modele_primitif(avec_lidar=False):
    """Repli si l'URDF ou les maillages sont introuvables : le Burger en formes simples (meme gabarit)."""
    sombre, noir, blanc = (0.30, 0.30, 0.32, 1.0), (0.08, 0.08, 0.08, 1.0), (0.95, 0.95, 0.95, 1.0)
    pieces = [dict(nom="base", type="CUBE", T=mat_rpy(-0.032, 0, 0.060, 0, 0, 0), echelle=(0.14, 0.14, 0.08), rgba=sombre),
              dict(nom="nez", type="CUBE", T=mat_rpy(0.030, 0, 0.060, 0, 0, 0), echelle=(0.02, 0.09, 0.02), rgba=blanc),
              dict(nom="roue_g", type="CYLINDER", T=mat_rpy(0, 0.08, 0.033, -math.pi / 2, 0, 0), echelle=(0.066, 0.066, 0.018), rgba=noir),
              dict(nom="roue_d", type="CYLINDER", T=mat_rpy(0, -0.08, 0.033, -math.pi / 2, 0, 0), echelle=(0.066, 0.066, 0.018), rgba=noir)]
    if avec_lidar:
        pieces.append(dict(nom="lds", type="CYLINDER", T=mat_rpy(-0.032, 0, 0.115, 0, 0, 0), echelle=(0.07, 0.07, 0.04), rgba=noir))
    return pieces


def fichier_maillage(urdf, mesh):
    """'package://turtlebot3_description/meshes/...' -> chemin du fichier sur le disque (None si non resolu)."""
    if mesh.startswith("package://"):
        pkg, _, rel = mesh[len("package://"):].partition("/")
        try:
            from ament_index_python.packages import get_package_share_directory
            return os.path.join(get_package_share_directory(pkg), rel)
        except Exception:                                              # noqa: BLE001
            return os.path.join(os.path.dirname(os.path.dirname(urdf)), rel)    # .../share/<paquet>/urdf/x.urdf -> .../share/<paquet>/
    if mesh.startswith("file://"):
        return mesh[len("file://"):]
    return mesh


def charger_modele(avec_lidar=False, urdf=None, verbeux=True):
    """-> (pieces, source). Les maillages sont references par 'package://turtlebot3_description/...' : RViz les trouve si le
    paquet est installe et si le terminal de RViz a le meme environnement ROS (c'est le cas : rviz2 est lance par ce script).
    Chaque raison d'un repli sur les formes simples est ecrite (jamais de repli silencieux)."""
    def dit(msg):
        if verbeux:
            print(msg, flush=True)
    if urdf and not os.path.isfile(urdf):
        dit(f"--urdf {urdf} : fichier introuvable")
        urdf = None
    chemin = urdf or trouver_urdf()
    if not chemin:
        dit("URDF du Burger introuvable. Emplacements essayes :")
        for p in candidats_urdf():
            dit("   " + p)
        return modele_primitif(avec_lidar), "formes simples (URDF introuvable : voir ci-dessus ; --urdf CHEMIN pour l'indiquer)"
    try:
        pieces = lire_urdf(chemin, exclure=() if avec_lidar else ("base_scan",))
    except (ET.ParseError, OSError) as ex:
        dit(f"URDF {chemin} illisible ({ex})")
        return modele_primitif(avec_lidar), "formes simples (URDF illisible)"
    if not pieces:
        dit(f"URDF {chemin} lu, mais aucune piece visuelle a maillage n'y a ete trouvee. Contenu :")
        try:
            d = diagnostic_urdf(chemin)
            dit(f"   balise racine : {d['racine']} ; {len(d['liens'])} liens : {', '.join(map(str, d['liens']))}")
            dit("   joints (parent -> enfant) : " + ", ".join(f"{p}->{c}" for p, c in d["joints"]))
            dit("   visuels : " + ", ".join(f"{n}:{g}" for n, g in d["visuels"]))
        except Exception as ex:                                        # noqa: BLE001
            dit(f"   (diagnostic impossible : {ex})")
        return modele_primitif(avec_lidar), "formes simples (URDF sans maillage utilisable)"
    absents = [p["mesh"] for p in pieces if not os.path.isfile(fichier_maillage(chemin, p["mesh"]) or "")]
    if absents:
        dit("maillage(s) introuvable(s) sur le disque : " + ", ".join(absents))
        return modele_primitif(avec_lidar), "formes simples (maillages introuvables)"
    noms = ", ".join(os.path.basename(p["mesh"]) for p in pieces)
    return pieces, f"URDF {chemin} ({len(pieces)} pieces : {noms}{'' if avec_lidar else ' ; lidar retire'})"


# ---------------------------------------------------------------------------------------------------------------
# Marqueurs : specifications simples (dictionnaires), converties en messages ROS plus bas
# ---------------------------------------------------------------------------------------------------------------
def spec(type_, ns, id_, pose=(0, 0, 0, 0, 0, 0, 1), echelle=(1, 1, 1), rgba=(1, 1, 1, 1), **kw):
    d = dict(type=type_, ns=ns, id=id_, pose=tuple(pose), echelle=tuple(echelle), rgba=tuple(rgba), action=0)
    d.update(kw)
    return d


class Decor:
    """Tout ce qui est calcule a partir de la configuration du noeud (/tracking/config) : decor fixe et robot."""

    def __init__(self, cfg, arene=1.6, largeur=LARGEUR_BLEU, largeur_trace=LARGEUR_ROUGE, avec_lidar=False, pieces=None, fin=FIN_DEFAUT):
        self.cfg = cfg
        self.depart = tuple(cfg.get("start") or (0.0, 0.0, 0.0))
        P = np.asarray(cfg["path"], float)
        Pc = np.array([canon(self.depart, p[0], p[1])[:2] for p in P])
        self.c = (Pc.min(0) + Pc.max(0)) / 2.0                          # parcours centre sur l'origine de "map"
        self.Q = Pc - self.c
        self.N, self.per, self.duree = len(P), float(cfg["periode"]), float(cfg["duree"])
        self.pert = cfg.get("pert") or {}
        self.fin = float(fin)                                       # facteur applique a TOUTES les largeurs de traits
        self.zoom = max(0.5, arene / 1.6)                           # arene agrandie (--echelle) : les petits symboles fixes (chevrons, damier) suivent
        self.arene, self.largeur, self.largeur_trace = arene, largeur * self.fin, largeur_trace * self.fin
        self.pieces = pieces if pieces is not None else modele_primitif(avec_lidar)
        pr = cfg.get("params") or {}
        self.mot_tour = "huit" if str(pr.get("traj", "circle")).lower() == "eight" else "tour"     # compteur : "tour 2/3" ou "huit 1/2"
        il = str(pr.get("inner_loop", "none")).replace("none", "sans")
        self.titre = titre_essai(LABEL_CFG.get(il, il), self.pert, self.duree)
        if self.pert.get("cue"):
            self.titre = self.titre.split("\n")[0]                   # mode repere : l'horaire n'est pas affiche (la perturbation est aleatoire)
        self.marques = [(nom, self.carte(*canon(self.depart, mx, my)[:2])) for nom, (mx, my) in cfg.get("marques", [])[:10]]
        # titre et ligne d'etat : sur le sol de l'arene, juste au-dela du parcours (pas au bord de l'ecran)
        self.y_texte = float(min(np.abs(self.Q[:, 1]).max() + 0.34, arene / 2.0 - 0.08))

    # --- repere
    def carte(self, x, y):
        """Repere canonique -> repere de RViz ("map")."""
        return float(x - self.c[0]), float(y - self.c[1])

    def pose_carte(self, x, y, phi):
        """Pose odom (x, y, phi) du robot -> (x, y, phi) dans "map"."""
        xc, yc, pc = canon(self.depart, x, y, phi)
        return (*self.carte(xc, yc), pc)

    def tf_map_odom(self):
        """Transformation fixe map -> odom : (tx, ty, lacet), pour que le modele du robot (TF) et les marqueurs coincident."""
        sx, sy, sp = self.depart
        c, s = math.cos(-sp), math.sin(-sp)
        return (c * (-sx) - s * (-sy) - self.c[0], s * (-sx) + c * (-sy) - self.c[1], -sp)

    def _idx(self, t):
        return int(((t % self.per) / self.per) * self.N) % self.N

    # --- decor fixe
    def statique(self):
        out = []
        a = self.arene / 2.0
        n = len(self.Q)
        out.append(spec("CUBE", "sol", 0, pose=(0.0, 0.0, -0.0015, 0, 0, 0, 1), echelle=(self.arene, self.arene, 0.002), rgba=SOL))
        out.append(spec("LINE_STRIP", "arene", 0, echelle=(LARGEUR_ARENE * self.fin, 0, 0), rgba=JAUNE,
                        points=[(-a, -a, 0.004), (a, -a, 0.004), (a, a, 0.004), (-a, a, 0.004), (-a, -a, 0.004)]))
        P = [(float(x), float(y)) for x, y in self.Q]
        boucle = P + [P[0]]
        # trajectoire : halo clair, bande bleue, pointilles clairs au centre (visibles tant que le robot n'est pas passe)
        out.append(spec("LINE_STRIP", "trajectoire", 1, echelle=(self.largeur * 2.0, 0, 0), rgba=BLEU_HALO, points=[(x, y, 0.006) for x, y in boucle]))
        out.append(spec("LINE_STRIP", "trajectoire", 0, echelle=(self.largeur, 0, 0), rgba=BLEU, points=[(x, y, 0.008) for x, y in boucle]))
        pas = max(2, n // 45)
        tirets = []
        for i in range(0, n, pas):
            for q in range(max(1, pas // 2)):
                (x0, y0), (x1, y1) = P[(i + q) % n], P[(i + q + 1) % n]
                tirets += [(x0, y0, 0.0095), (x1, y1, 0.0095)]
        out.append(spec("LINE_LIST", "trajectoire", 2, echelle=(0.002 * self.fin, 0, 0), rgba=BLEU_CLAIR, points=tirets))
        # sens de parcours : 11 chevrons fins (« > » poses sur la bande), plus discrets que des fleches pleines
        for k in range(1, 12):
            i = (k * n) // 12
            j = (i + 1) % n
            cap_i = math.atan2(P[j][1] - P[i][1], P[j][0] - P[i][0])
            tx_, ty_, nx_, ny_ = math.cos(cap_i), math.sin(cap_i), -math.sin(cap_i), math.cos(cap_i)
            px, py = P[i]
            z = self.zoom
            pointe = (px + 0.014 * z * tx_, py + 0.014 * z * ty_, 0.0105)
            ailes = [(px - 0.008 * z * tx_ + s * 0.016 * z * nx_, py - 0.008 * z * ty_ + s * 0.016 * z * ny_, 0.0105) for s in (1, -1)]
            out.append(spec("LINE_LIST", "sens", k, echelle=(0.003 * self.fin, 0, 0), rgba=BLEU_CLAIR,
                            points=[ailes[0], pointe, pointe, ailes[1]]))
        # depart / arrivee : damier en travers de la trajectoire
        x0, y0 = P[0]
        j1 = 1 if n > 1 else 0
        cap = math.atan2(P[j1][1] - y0, P[j1][0] - x0)
        tx, ty, nx, ny = math.cos(cap), math.sin(cap), -math.sin(cap), math.cos(cap)
        for k in range(2):
            for j in range(6):
                off, al = (j - 2.5) * 0.012 * self.zoom, (k - 0.5) * 0.012 * self.zoom
                out.append(spec("CUBE", "ligne_depart", k * 6 + j, pose=(x0 + nx * off + tx * al, y0 + ny * off + ty * al, 0.011, *quat_lacet(cap)),
                                echelle=(0.012 * self.zoom, 0.012 * self.zoom, 0.002), rgba=NOIR if (j + k) % 2 == 0 else BLANC))
        r0 = math.hypot(x0, y0)
        ox, oy = (x0 / r0, y0 / r0) if r0 > 0.05 else (nx, ny)
        # etiquette sur un mat fin, au-dessus du robot (le robot arrete sur la ligne d'arrivee ne la cache pas)
        mx, my = x0 + 0.10 * ox, y0 + 0.10 * oy
        out.append(spec("CYLINDER", "depart", 0, pose=(mx, my, 0.14, 0, 0, 0, 1), echelle=(0.006, 0.006, 0.28), rgba=NOIR))
        out.append(spec("TEXT_VIEW_FACING", "depart", 1, pose=(mx, my, 0.31, 0, 0, 0, 1), echelle=(0, 0, 0.035), rgba=ENCRE,
                        texte="depart / arrivee"))
        # Perturbation : RIEN n'est dessine d'avance. Une vraie perturbation est aleatoire et inconnue de la commande :
        # on la montre quand elle SE PRODUIT (anneau autour du robot, et une pastille orange posee a l'endroit ou le robot
        # se trouvait a ce moment-la, voir Appli._maj_perturbe et Decor.dynamique).
        for k, (nom, (x, y)) in enumerate(self.marques):
            out.append(spec("CUBE", "repere", 2 * k, pose=(x, y, 0.002, 0, 0, 0, 1), echelle=(0.22, 0.22, 0.004), rgba=(*ORANGE[:3], 0.6)))
            out.append(spec("TEXT_VIEW_FACING", "repere", 2 * k + 1, pose=(x, y, 0.06, 0, 0, 0, 1), echelle=(0, 0, 0.035), rgba=ENCRE, texte=nom))
        out.append(spec("TEXT_VIEW_FACING", "titre", 0, pose=(0.0, self.y_texte, 0.02, 0, 0, 0, 1), echelle=(0, 0, 0.04), rgba=ENCRE, texte=self.titre))
        return out

    def tours(self, t):
        """(tour en cours, nombre de tours) pour un temps de suivi t."""
        total = max(1, int(round(self.duree / self.per)))
        return min(total, int(max(t, 0.0) // self.per) + 1), total

    # --- ce qui bouge
    def perturbation_a(self, t):
        return pert_en_cours(self.pert, t)

    def robot(self, x, y, phi):
        """Pieces du robot a la pose (x, y, phi) de "map"."""
        Tr = mat_lacet(x, y, phi)
        out = []
        for k, pc in enumerate(self.pieces):
            pose = pose_de(Tr @ pc["T"])
            if pc["type"] == "MESH":
                out.append(spec("MESH_RESOURCE", "robot", k, pose=pose, echelle=pc["echelle"], rgba=pc["rgba"], mesh=pc["mesh"]))
            else:
                out.append(spec(pc["type"], "robot", k, pose=pose, echelle=pc["echelle"], rgba=pc["rgba"]))
        return out

    def dynamique(self, pose, trace, ligne, perturbe, fini=False, evenements=()):
        """pose = (x, y, phi) dans "map" ; trace = liste de points (x, y, z) de "map" ; ligne = texte d'etat."""
        x, y, phi = pose
        out = self.robot(x, y, phi)
        if len(trace) >= 2:
            # trace de peinture : liseré rouge sombre dessous (+ 2 mm de chaque cote), trait rouge dessus,
            # peinture fraiche plus claire sur les derniers points
            out.append(spec("LINE_STRIP", "trace", 1, echelle=(self.largeur_trace + LISERE_ROUGE * self.fin, 0, 0), rgba=ROUGE_BORD, points=trace, cache=True, z=0.0125))
            out.append(spec("LINE_STRIP", "trace", 0, echelle=(self.largeur_trace, 0, 0), rgba=ROUGE, points=trace, cache=True,
                            degrade=(100, ROUGE, ROUGE_FRAIS)))
        for k, (ex, ey) in enumerate(list(evenements)[:60]):          # une pastille par perturbation DEJA produite, a la position du robot a ce moment
            out.append(spec("SPHERE", "pert_evt", k, pose=(float(ex), float(ey), 0.016, 0, 0, 0, 1), echelle=(0.022,) * 3, rgba=ORANGE))
        if perturbe:
            # perturbation en cours : anneau orange fin autour du robot + disque tres leger
            anneau = [(x + 0.16 * math.cos(2 * math.pi * q / 48), y + 0.16 * math.sin(2 * math.pi * q / 48), 0.005) for q in range(49)]
            out.append(spec("CYLINDER", "halo", 0, pose=(x, y, 0.003, 0, 0, 0, 1), echelle=(0.32, 0.32, 0.004), rgba=(*ORANGE[:3], 0.22)))
            out.append(spec("LINE_STRIP", "halo", 1, echelle=(0.006 * self.fin, 0, 0), rgba=ORANGE, points=anneau))
        else:
            out.append(spec("CYLINDER", "halo", 0, action=2))
            out.append(spec("LINE_STRIP", "halo", 1, action=2))
        out.append(spec("TEXT_VIEW_FACING", "etat", 0, pose=(0.0, -self.y_texte, 0.02, 0, 0, 0, 1), echelle=(0, 0, 0.045),
                        rgba=VERT_FONCE if fini else ENCRE, texte=ligne))
        return out


class Trace:
    """Trace rouge : un point est ajoute seulement quand le robot a bouge (>= 3 mm)."""

    def __init__(self, pas=0.003, z=0.014):
        self.pas, self.z, self.pts = pas, z, []

    def ajouter(self, x, y):
        if self.pts:
            px, py, _ = self.pts[-1]
            if math.hypot(x - px, y - py) < self.pas:
                return False
        self.pts.append((float(x), float(y), self.z))
        return True


def ligne_etat(t, e_mm, st, perturbe, pert, tour=None, mot="tour"):
    if st != "TRACK":
        txt = f"approche du depart ({st})"
    else:
        txt = (f"{mot} {tour[0]}/{tour[1]} | " if tour else "") + f"t = {vir(t, '.1f')} s | erreur {vir(e_mm, '.1f')} mm"
    if perturbe:
        if (pert or {}).get("ressenti"):
            txt += "\nPERTURBATION RESSENTIE"
        else:
            txt += ("\nSOUFFLER MAINTENANT" if (pert or {}).get("cue") else "\nPERTURBATION : " + texte_pert(pert))   # 2e ligne : une seule deborderait de l'arene
    return txt


def ligne_fin(moy, mx, interrompu=False, t=0.0):
    """Ligne affichee quand l'essai est fini (duree atteinte) ou arrete avant la fin (Ctrl+C, panne)."""
    if interrompu:
        return f"ARRETE | essai interrompu a t = {vir(t, '.1f')} s"
    return f"TERMINE | erreur moyenne {vir(moy, '.1f')} mm | max {vir(mx, '.1f')} mm"


# ---------------------------------------------------------------------------------------------------------------
# Configuration de RViz2
# ---------------------------------------------------------------------------------------------------------------
def config_rviz(arene=1.6, vue="incline", sujet="/suivi/markers", robotmodel=False, desc="/robot_description", zoom=1.0):
    rm = "true" if robotmodel else "false"
    pitch, dist = (0.80, 2.7) if vue == "incline" else (1.50, 2.4)
    dist = round(dist * zoom, 2)                                  # arene agrandie (--echelle) : la camera recule dans la meme proportion
    return f"""Panels:
  - Class: rviz_common/Displays
    Name: Displays
    Property Tree Widget:
      Expanded:
        - /Suivi1
      Splitter Ratio: 0.5
    Tree Height: 300
  - Class: rviz_common/Views
    Expanded:
      - /Current View1
    Name: Views
    Splitter Ratio: 0.5
Visualization Manager:
  Class: ""
  Displays:
    - Alpha: 0.6
      Cell Size: 0.2
      Class: rviz_default_plugins/Grid
      Color: 150; 150; 155
      Enabled: true
      Line Style:
        Line Width: 0.02
        Value: Lines
      Name: Grille (0,2 m)
      Normal Cell Count: 0
      Offset:
        X: 0
        Y: 0
        Z: 0
      Plane: XY
      Plane Cell Count: 14
      Reference Frame: <Fixed Frame>
      Value: true
    - Class: rviz_default_plugins/MarkerArray
      Enabled: true
      Name: Suivi
      Namespaces: {{}}
      Topic:
        Depth: 20
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: {sujet}
      Value: true
    - Alpha: 1
      Class: rviz_default_plugins/RobotModel
      Collision Enabled: false
      Description File: ""
      Description Source: Topic
      Description Topic:
        Depth: 5
        Durability Policy: Transient Local
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: {desc}
      Enabled: {rm}
      Links:
        All Links Enabled: true
        Expand Joint Details: false
        Expand Link Details: false
        Expand Tree: false
        Link Tree Style: Links in Alphabetic Order
        base_scan:
          Alpha: 1
          Show Axes: false
          Show Trail: false
          Value: false
      Mass Properties:
        Inertia: false
        Mass: false
      Name: RobotModel (TurtleBot du robot reel, sans lidar)
      TF Prefix: ""
      Update Interval: 0
      Value: {rm}
      Visual Enabled: true
  Enabled: true
  Global Options:
    Background Color: 226; 228; 232
    Fixed Frame: map
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Interact
      Hide Inactive Objects: true
  Transformation:
    Current:
      Class: rviz_default_plugins/TF
  Value: true
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: {dist}
      Enable Stereo Rendering:
        Stereo Eye Separation: 0.06
        Stereo Focal Distance: 1
        Swap Stereo Eyes: false
        Value: false
      Focal Point:
        X: 0
        Y: 0
        Z: 0
      Focal Shape Fixed Size: true
      Focal Shape Size: 0.05
      Invert Z Axis: false
      Name: Current View
      Near Clip Distance: 0.01
      Pitch: {pitch}
      Target Frame: <Fixed Frame>
      Value: Orbit (rviz)
      Yaw: 0.9
    Saved: ~
Window Geometry:
  Displays:
    collapsed: false
  Height: 900
  Width: 1400
  Hide Left Dock: false
  Hide Right Dock: true
"""


# ---------------------------------------------------------------------------------------------------------------
# Conversion specifications -> messages ROS (visualization_msgs)
# ---------------------------------------------------------------------------------------------------------------
TYPES = dict(ARROW=0, CUBE=1, SPHERE=2, CYLINDER=3, LINE_STRIP=4, LINE_LIST=5, TEXT_VIEW_FACING=9, MESH_RESOURCE=10)


def texte_rviz(t, espace="_", ascii_seul=True):
    """Texte d'un marqueur TEXT_VIEW_FACING.

    Sur ce PC, RViz2 laisse un trou de plusieurs lettres a la place d'une espace (mots separes de ~1 m), et ni le point
    median ni les lettres accentuees ne s'affichent (caracteres hors de la plage ASCII de la police de RViz). On ecrit donc :
    - en ASCII pur (accents retires) ;
    - sans espace : un caractere ASCII ordinaire (\u00ab _ \u00bb par defaut) tient lieu d'espace ; la ponctuation est collee
      (\u00ab 5,7s \u00bb, \u00ab t=5,7s \u00bb, \u00ab a|b \u00bb) pour que le texte reste court ; les retours a la ligne sont conserves.
    espace=' ' garde les espaces telles quelles (--espace ' ')."""
    compact = espace != " "
    t = t.replace(" \u2014 ", " | " if compact else " - ").replace("\u2014", "-").replace("\u00d7", "x")
    if ascii_seul:
        import unicodedata
        t = unicodedata.normalize("NFKD", t).encode("ascii", "ignore").decode("ascii")
    if not compact:
        return t
    t = re.sub(r" +([|=/+]) +", r"\1", t)                              # \u00ab a | b \u00bb -> \u00ab a|b \u00bb, \u00ab t = 5 \u00bb -> \u00ab t=5 \u00bb (\u00ab w +0,06 \u00bb inchange)
    t = re.sub(r" +([:;,!?])", r"\1", t)                               # pas d'espace avant la ponctuation
    t = re.sub(r"(\d) +(mm|cm|m|s)\b", r"\1\2", t)                     # \u00ab 5,7 s \u00bb -> \u00ab 5,7s \u00bb
    return t.replace(" ", espace)


class Convertisseur:
    def __init__(self, Marker, MarkerArray, Point, espace="_", taille_texte=1.0, ascii_seul=True, ColorRGBA=None):
        self.Marker, self.MarkerArray, self.Point, self.ColorRGBA = Marker, MarkerArray, Point, ColorRGBA
        self.couleurs = {}
        self.espace, self.taille_texte, self.ascii_seul = espace, taille_texte, ascii_seul
        self.cache = {}

    def marqueur(self, s):
        m = self.Marker()
        m.header.frame_id = "map"                                      # horodatage 0 : « derniere transformation connue »
        m.ns, m.id, m.type, m.action = s["ns"], s["id"], TYPES[s["type"]], s["action"]
        if s["action"] != 0:
            return m
        p = s["pose"]
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(p[0]), float(p[1]), float(p[2])
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = (float(v) for v in p[3:7])
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in s["echelle"])
        m.color.r, m.color.g, m.color.b, m.color.a = (float(v) for v in s["rgba"])
        if "points" in s:
            pts = s["points"]
            cle = (s["ns"], s["id"])
            deja = self.cache.get(cle)
            if s.get("cache") and deja is not None and deja[0] is pts and len(pts) >= len(deja[1]):
                lst = deja[1]                                          # trace : on ne convertit que les nouveaux points
            else:
                lst = []
            z = s.get("z")
            for q in pts[len(lst):]:
                pt = self.Point()
                pt.x, pt.y, pt.z = float(q[0]), float(q[1]), float(q[2] if z is None else z)
                lst.append(pt)
            if s.get("cache"):
                self.cache[cle] = (pts, lst)
            m.points = list(lst)
            if "degrade" in s and self.ColorRGBA is not None and len(pts) > 0:      # couleur par sommet : degrade sur les K derniers points
                K, c0, c1 = s["degrade"]
                n = len(pts)
                k = min(K, n)
                m.colors = [self._couleur(c0)] * (n - k) + [self._couleur(tuple(u + (v - u) * (i + 1) / k for u, v in zip(c0, c1))) for i in range(k)]
        if "texte" in s:
            m.text = texte_rviz(s["texte"], self.espace, self.ascii_seul)
            m.scale.z *= self.taille_texte
        if "mesh" in s:
            m.mesh_resource = s["mesh"]
            m.mesh_use_embedded_materials = False
        return m

    def _couleur(self, rgba):
        cle = tuple(round(float(v), 3) for v in rgba)
        c = self.couleurs.get(cle)
        if c is None:
            c = self.ColorRGBA()
            c.r, c.g, c.b, c.a = cle
            self.couleurs[cle] = c
        return c

    def tableau(self, specs, effacer_tout=False):
        a = self.MarkerArray()
        if effacer_tout:
            m = self.Marker()
            m.header.frame_id = "map"
            m.action = 3                                               # DELETEALL
            a.markers.append(m)
        for s in specs:
            a.markers.append(self.marqueur(s))
        return a

    def oublier_trace(self):
        self.cache = {}


# ---------------------------------------------------------------------------------------------------------------
# Donnees des modes de repetition (rejeu d'un log, jumeau numerique)
# ---------------------------------------------------------------------------------------------------------------
def interp(s, t):
    """Pose (x, y, phi) de la serie s a l'instant t (interpolation lineaire)."""
    n = bisect_right(s.t, t)
    if n == 0:
        return s.x[0], s.y[0], s.phi[0]
    if n >= len(s.t):
        return s.x[-1], s.y[-1], s.phi[-1]
    i, j = n - 1, n
    f = (t - s.t[i]) / max(s.t[j] - s.t[i], 1e-9)
    return (s.x[i] + f * (s.x[j] - s.x[i]), s.y[i] + f * (s.y[j] - s.y[i]), s.phi[i] + f * wrap(s.phi[j] - s.phi[i]))


def charger_fichiers(a, ros_params):
    """--rejouer / --previsu -> (cfg au format du noeud, serie du robot a montrer)."""
    params = None
    if a.rejouer:
        serie, pose0 = lire_csv(a.rejouer)
        nom = os.path.basename(a.rejouer)[:-4]
        try:
            if a.campagne:
                cas, cfg_, *forme = a.campagne.split(":")                         # cas:config[:cercle|huit]
            else:
                cas, cfg_, _rep = nom.split("__")
                forme = []
            params = campagne_params(cas, cfg_, *forme)
        except (ValueError, SystemExit):
            params = None
        if ros_params:                                                 # --ros-args -p ... : complete (ou remplace) les parametres du cas ; utile quand le cas
            params = {**(params or {}), **typer_params(ros_params)}    # n'est pas connu du jumeau (ex. loin10_chocs : pert_w_bias, pert_t0, ... pour les anneaux)
        ref = serie
    else:
        pose0 = tuple(float(v) for v in a.pose0.split(",")) if a.pose0 else (0.0, 0.0, 0.0)
        params = dict(ros_params)
        if a.campagne:
            params = {**campagne_params(*a.campagne.split(":")), **params}
        if not params:
            raise SystemExit("--previsu : donner --campagne cas:config et/ou --ros-args -p ...")
        fd, out = tempfile.mkstemp(suffix=".csv")
        os.close(fd)
        print("calcul du jumeau numerique ...", flush=True)
        lancer_jumeau(out, params=params, pose0=pose0)
        serie, _ = lire_csv(out)
        ref = serie
    per, path = periode_et_chemin(ref)
    cfg = dict(path=path.tolist(), periode=per, duree=serie.t[-1], pert=pert_depuis_params(params or {}),
               marques=parse_marques(a.marque, pose0), params=params or {}, pose0=list(pose0))
    return cfg, serie


def typer_params(p):
    out = {}
    for k, v in p.items():
        s = str(v)
        if s.lower() in ("true", "false"):
            out[k] = s.lower() == "true"
            continue
        try:
            out[k] = float(s) if any(c in s for c in ".eE") else int(s)
        except ValueError:
            out[k] = s
    return out


def parse():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--rejouer", metavar="LOG.csv", help="rejoue un log du robot (repetition sans robot)")
    g.add_argument("--previsu", action="store_true", help="jumeau numerique a la place du robot (--campagne cas:config)")
    ap.add_argument("--depart", action="store_true", help="Entree = envoie /tracking/go (noeud lance avec wait_go:=true)")
    ap.add_argument("--campagne", help="cas:config[:forme], ex. gain_w:fntsm_dob  ou  chocs_w:fntsm_dob:huit (le huit)")
    ap.add_argument("--pose0", help="x,y,phi du robot au depart (previsu)")
    ap.add_argument("--sans-rviz", action="store_true", help="n'ouvre pas RViz2 (deja ouvert avec suivi.rviz)")
    ap.add_argument("--avec-lidar", action="store_true", help="affiche aussi le lidar (retire par defaut)")
    ap.add_argument("--urdf", metavar="FICHIER", help="URDF du Burger (par defaut : celui du paquet turtlebot3_description)")
    ap.add_argument("--diag-modele", action="store_true", help="affiche d'ou vient le modele du TurtleBot (URDF, pieces, maillages) et quitte")
    ap.add_argument("--robotmodel", action="store_true",
                    help="le TurtleBot est dessine par l'affichage RobotModel de RViz (modele sans lidar + TF du robot reel) : "
                         "c'est le comportement par defaut en temps reel")
    ap.add_argument("--marqueurs", action="store_true",
                    help="temps reel : dessine le robot avec des marqueurs (maillages de l'URDF) au lieu de RobotModel ; "
                         "c'est le mode des repetitions sans robot (--previsu, --rejouer)")
    ap.add_argument("--espace", default="_", help="caractere ASCII tenant lieu d'espace dans les textes de RViz (defaut : _) ; "
                                                    "' ' pour garder les espaces (RViz les rend trop larges sur ce PC)")
    ap.add_argument("--taille-texte", type=float, default=1.0, help="facteur sur la taille des textes (defaut 1)")
    ap.add_argument("--texte-accents", action="store_true", help="garde les accents dans les textes (par defaut : ASCII pur)")
    ap.add_argument("--texte-ascii", action="store_true", help=argparse.SUPPRESS)          # ancienne option : c'est desormais le comportement par defaut
    ap.add_argument("--arene", type=float, default=None, help="cote de l'arene jaune (m) ; defaut : 1,6 m a l'echelle 1, 1,6 + 0,9 (echelle - 1) sinon (2,5 m pour --echelle 2)")
    ap.add_argument("--echelle", type=float, default=1.0, help="taille de la trajectoire (ECHELLE de run_campagne.sh) : 1 = taille d'origine, 2 = deux fois plus grande ; "
                    "agrandit l'arene, recule la camera, et garde les traits et les textes lisibles")
    ap.add_argument("--vue", choices=["incline", "haut"], default="incline", help="camera initiale de RViz")
    ap.add_argument("--signal-souffleur", action="store_true",
                    help="affiche aussi l'HORAIRE des rafales (anneau et texte SOUFFLER MAINTENANT) : aide pour la personne qui souffle ; "
                         "par defaut, RIEN n'est marque tant que le robot ne ressent pas la perturbation")
    ap.add_argument("--seuil-w", type=float, default=0.15, help="perturbation ressentie : seuil de |dh_w| (rad/s), releve automatiquement si le bruit est plus fort")
    ap.add_argument("--base", type=float, nargs=2, default=[1.0, 4.0], metavar=("T0", "T1"),
                    help="perturbation ressentie : fenetre (s de suivi) ou le bruit de l'estimation est mesure, sans souffle ; defaut 1 4. "
                         "Essai a depart decale : une fenetre APRES la convergence (ex. --base 9 12) ; rien n'est detecte avant T0")
    ap.add_argument("--seuil-v", type=float, default=0.03, help="perturbation ressentie : seuil de |dh_v| (m/s), releve automatiquement si le bruit est plus fort")
    ap.add_argument("--fin", type=float, default=FIN_DEFAUT, help="facteur sur TOUTES les largeurs de traits (defaut 0,3 ; version 6 : 0,5 ; version 5 : 1 ; 0,2 = encore plus fin)")
    ap.add_argument("--largeur", type=float, default=LARGEUR_BLEU, help="largeur de la bande bleue de la trajectoire (m)")
    ap.add_argument("--largeur-trace", type=float, default=LARGEUR_ROUGE, help="largeur de la trace rouge (m) ; plus fine que la bande bleue "
                                                                                "elle reste dedans, plus large elle la recouvre")
    ap.add_argument("--marque", action="append", metavar="nom:x,y", help="repere au sol (repere du robot au depart)")
    ap.add_argument("--vitesse", type=float, default=1.0, help="vitesse de lecture (rejeu, previsu)")
    ap.add_argument("--boucle", action="store_true", help="recommence a la fin (rejeu, previsu)")
    ap.add_argument("--attendre", action="store_true", help="rejeu, previsu : attend la touche Entree avant de demarrer (lancer d'abord l'enregistrement d'ecran ; a utiliser SANS --boucle)")
    ap.add_argument("--config-rviz", default="suivi.rviz", help="fichier de configuration RViz ecrit au lancement")
    ap.add_argument("--ecrire-config", metavar="FICHIER", help="ecrit seulement le fichier de configuration RViz et quitte")
    argv = sys.argv[1:]
    ros = []
    if "--ros-args" in argv:
        i = argv.index("--ros-args")
        argv, ros = argv[:i], argv[i + 1:]
    params, j = {}, 0
    while j < len(ros):
        if ros[j] == "-p" and j + 1 < len(ros) and ":=" in ros[j + 1]:
            k, v = ros[j + 1].split(":=", 1)
            params[k] = v
            j += 2
        else:
            raise SystemExit(f"argument inattendu apres --ros-args : {ros[j]}")
    a = ap.parse_args(argv)
    if not 0.5 <= a.echelle <= 3.0:
        raise SystemExit("--echelle : un nombre entre 0,5 et 3 est attendu")
    if a.arene is None:
        a.arene = 1.6 + 0.9 * (a.echelle - 1.0)
    a.zoom = a.arene / 1.6                                        # facteur de la camera, des traits et des textes (1 a l'echelle 1)
    a.taille_texte = a.taille_texte * a.zoom
    return a, params


# ---------------------------------------------------------------------------------------------------------------
# Programme
# ---------------------------------------------------------------------------------------------------------------
class Appli:
    """Noeud ROS : marqueurs + TF fixe. Modes : direct (topics /tracking/*), rejeu, previsu."""

    def __init__(self, a, node, ros_params, M, pieces, source_modele):
        self.a, self.node, self.M = a, node, M
        self.pieces = pieces
        self.conv = Convertisseur(M["Marker"], M["MarkerArray"], M["Point"], a.espace, a.taille_texte, not a.texte_accents, M.get("ColorRGBA"))
        self.pub = node.create_publisher(M["MarkerArray"], "/suivi/markers", 10)
        self.pub_tf = node.create_publisher(M["TFMessage"], "/tf_static", M["qos_statique"])
        self.file = queue.Queue()
        self.decor = None
        self.trace = Trace()
        self.pose = None                                              # (x, y, phi) dans "map"
        self.ligne, self.perturbe = "", False
        self.evenements = []                                          # positions (x, y de "map") ou une perturbation a COMMENCE
        self._init_ressenti()
        self.static_specs, self.envoyer_statique, self.t_stat = [], False, 0.0
        self.pret_affiche, self.t_msg = False, 0.0
        self.serie = self.cfg_fichier = None
        self.t_lect, self.t_prec, self.n_trace = 0.0, time.monotonic(), 0
        self.pub_go = None
        self.wait_go = False
        self.fini = self.interrompu = False
        self.n_e, self.s_e, self.m_e, self.ts, self.t_etat = 0, 0.0, 0.0, 0.0, None
        self.publier_tf_defaut()                                      # le repere "map" existe avant meme le nœud de suivi : pas d'erreur rouge dans RViz
        print(f"Modele du robot : {source_modele}", flush=True)
        if getattr(a, "description_xml", None):
            from std_msgs.msg import String
            self.pub_desc = node.create_publisher(String, "/suivi/robot_description", M["qos_statique"])
            d = String()
            d.data = a.description_xml
            self.pub_desc.publish(d)                                  # TRANSIENT_LOCAL : RViz la recoit meme s'il s'ouvre apres
        if a.rejouer or a.previsu:
            self.cfg_fichier, self.serie = charger_fichiers(a, ros_params)
            self.recoit_cfg(self.cfg_fichier)
            self.parti = not a.attendre
            if a.attendre:                                            # le rejeu ne demarre qu'a Entree : on lance le film d'abord
                def _attend_depart():
                    try:
                        sys.stdin.readline()
                    except Exception:                                  # noqa: BLE001
                        pass
                    self.parti = True
                print("\n" + "=" * 70 + "\n PRET : la scene est affichee dans RViz.\n"
                      " Lancer l'enregistrement d'ecran, puis Entree = le rejeu demarre (1 s d'immobilite, puis l'essai).\n"
                      " Arreter l'enregistrement quand « fin du rejeu » s'affiche ici, puis Ctrl+C.\n" + "=" * 70 + "\n", flush=True)
                threading.Thread(target=_attend_depart, daemon=True).start()
        else:
            from std_msgs.msg import String
            qos = M["qos_cfg"]
            node.create_subscription(String, "/tracking/config", lambda m: self.file.put(("cfg", json.loads(m.data))), qos)
            node.create_subscription(String, "/tracking/state", lambda m: self.file.put(("st", json.loads(m.data))), 10)
            if a.depart:
                from std_msgs.msg import Empty
                self.pub_go = node.create_publisher(Empty, "/tracking/go", 10)
                self.Empty = Empty
                attendre_entree(self.file)
            print("En attente du noeud de suivi (le lancer avec -p viz:=true) ...", flush=True)
        node.create_timer(0.05, self.tic)

    # --- evenements
    def recoit_cfg(self, cfg):
        a = self.a
        if not (a.rejouer or a.previsu):
            cfg = dict(cfg)
            cfg["marques"] = parse_marques(a.marque, cfg["start"])
        self.decor = Decor(cfg, a.arene, a.largeur, a.largeur_trace, a.avec_lidar, self.pieces, a.fin * a.zoom)
        self.trace, self.n_trace = Trace(), 0
        self.evenements = []
        self._init_ressenti()
        self.conv.oublier_trace()
        d = self.decor
        x, y, ph = d.pose_carte(*(cfg.get("pose0") or cfg["start"]))
        self.pose = (x, y, ph)
        self.ligne, self.perturbe = "pret : en attente du depart", False
        self.fini = self.interrompu = False
        self.n_e, self.s_e, self.m_e, self.ts, self.t_etat = 0, 0.0, 0.0, 0.0, None
        self.static_specs, self.envoyer_statique = d.statique(), True
        self.publier_tf()
        self.wait_go = bool((cfg.get("params") or {}).get("wait_go"))
        self.pret_affiche = False
        print("Trajectoire recue : " + d.titre, flush=True)
        print("Perturbation : " + ("l'horaire du souffleur est affiche (--signal-souffleur)." if a.signal_souffleur else
              "marquee en orange SEULEMENT si le robot la ressent (estimation de l'observateur au-dessus du seuil)."), flush=True)

    def publier_tf_defaut(self):
        """map -> odom = identite, en attendant la configuration du nœud (remplacee des qu'elle arrive)."""
        self.envoyer_tf(0.0, 0.0, 0.0)

    def publier_tf(self):
        self.envoyer_tf(*self.decor.tf_map_odom())

    def envoyer_tf(self, tx, ty, lac):
        M = self.M
        t = M["TransformStamped"]()
        t.header.frame_id, t.child_frame_id = "map", "odom"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = float(tx), float(ty), 0.0
        t.transform.rotation.z, t.transform.rotation.w = math.sin(lac / 2.0), math.cos(lac / 2.0)
        msg = M["TFMessage"]()
        msg.transforms = [t]
        self.pub_tf.publish(msg)

    def etat(self, d):
        if self.decor is None:
            return
        x, y, ph = self.decor.pose_carte(d["x"], d["y"], d["phi"])
        self.pose = (x, y, ph)
        self.trace.ajouter(x, y)
        tr = d.get("st") == "TRACK" and d.get("ts", -1) >= 0 and d.get("xe") is not None
        e = 1000.0 * math.hypot(d["xe"], d["ye"]) if tr else 0.0
        if self.a.signal_souffleur:
            self._maj_perturbe(bool(d.get("pert")))                    # option : horaire du souffleur (aide), pas une mesure
            self.mode_pert = dict(self.decor.pert or {})
        else:
            self._maj_perturbe(self._ressent(d, tr))                   # par defaut : seulement ce que le robot RESSENT
            self.mode_pert = dict(self.decor.pert or {}, cue=False, ressenti=True)
        self.t_etat, self.interrompu = time.monotonic(), False
        if tr:
            self.n_e, self.s_e, self.m_e, self.ts = self.n_e + 1, self.s_e + e, max(self.m_e, e), d["ts"]
            if d["ts"] >= self.decor.duree - 0.1:                      # derniere pas de suivi : le noeud s'arrete et coupe la commande
                self.fini = True
        if self.fini:
            self.perturbe = False
            self.ligne = ligne_fin(self.s_e / max(self.n_e, 1), self.m_e)
        else:
            self.ligne = ligne_etat(d.get("ts", 0.0), e, d.get("st", "TRACK"), self.perturbe, self.mode_pert,
                                    self.decor.tours(d["ts"]) if tr else None, self.decor.mot_tour)

    def _init_ressenti(self):
        self.ressent, self.n_haut, self.n_bas, self.base, self.dh_absent_dit = False, 0, 0, [], False
        self.seuil_v, self.seuil_w = self.a.seuil_v, self.a.seuil_w
        self.mode_pert = {}

    def _ressent(self, d, tr):
        """Perturbation RESSENTIE par le robot : estimation de l'observateur dh = [v (m/s), w (rad/s)] au-dessus d'un seuil
        (2 pas de suite pour s'allumer, 3 pas sous la moitie du seuil pour s'eteindre). Ni l'horaire ni le signal du souffleur
        ne sont utilises. Le seuil est releve si le bruit de l'estimation, mesure de 1 a 4 s de suivi, est plus fort (mediane + 6 ecarts MAD)."""
        if not tr:
            return False
        dh = d.get("dh")
        if dh is None:
            if not self.dh_absent_dit:
                self.dh_absent_dit = True
                print("Pas d'estimation de perturbation dans l'etat du noeud (boucle interne sans observateur, ou ancien tracking_node.py) : "
                      "rien ne sera marque en orange.", flush=True)
            return False
        ts = float(d.get("ts", -1.0))
        if ts < self.a.base[0]:
            return False
        av, aw = abs(float(dh[0])), abs(float(dh[1]))
        if ts < self.a.base[1] and not self.ressent:
            self.base.append((av, aw))
            if len(self.base) >= 20:
                b = np.array(self.base)
                for j, (plancher, plafond) in enumerate(((self.a.seuil_v, 0.08), (self.a.seuil_w, 0.5))):
                    med = float(np.median(b[:, j]))
                    mad = 1.4826 * float(np.median(np.abs(b[:, j] - med)))
                    seuil = min(max(plancher, med + 6.0 * mad), plafond)
                    if j == 0:
                        self.seuil_v = seuil
                    else:
                        self.seuil_w = seuil
        depasse = av > self.seuil_v or aw > self.seuil_w
        bas = av < 0.5 * self.seuil_v and aw < 0.5 * self.seuil_w
        if not self.ressent:
            self.n_haut = self.n_haut + 1 if depasse else 0
            if self.n_haut >= 2:
                self.ressent, self.n_bas = True, 0
        else:
            self.n_bas = self.n_bas + 1 if bas else 0
            if self.n_bas >= 3:
                self.ressent, self.n_haut = False, 0
        return self.ressent

    def _maj_perturbe(self, nouveau):
        """Memorise l'etat de la perturbation ; au DEBUT de chacune (front montant), garde la position du robot a cet instant."""
        if nouveau and not self.perturbe and self.pose is not None:
            self.evenements.append((self.pose[0], self.pose[1]))
        self.perturbe = bool(nouveau)

    # --- depart sur signal
    def entree(self):
        if self.pub_go is None:
            return
        if not self.wait_go:
            print("(Entree sans effet : le noeud n'attend pas de signal, il faut -p wait_go:=true)", flush=True)
            return
        n = self.pub_go.get_subscription_count()
        if n < 1:
            print("DEPART REFUSE : personne n'ecoute /tracking/go (noeud lance avec wait_go:=true ? meme ROS_DOMAIN_ID ?). Rappuyez sur Entree.", flush=True)
            return
        self.pub_go.publish(self.Empty())
        print("DEPART envoye (/tracking/go).", flush=True)

    # --- minuteur 20 Hz
    def tic(self):
        import queue as _q
        for _ in range(500):
            try:
                kind, d = self.file.get_nowait()
            except _q.Empty:
                break
            if kind == "cfg":
                self.recoit_cfg(d)
            elif kind == "st":
                self.etat(d)
            elif kind == "entree":
                self.entree()
        if self.serie is not None:
            self.lecture()
        if self.decor is None:
            return
        now = time.monotonic()
        if (self.serie is None and not self.fini and not self.interrompu and self.t_etat is not None
                and self.n_e > 20 and now - self.t_etat > 1.5):         # plus d'etat : essai arrete avant la fin (Ctrl+C, panne)
            self.interrompu, self.perturbe = True, False
            self.ligne = ligne_fin(0.0, 0.0, True, self.ts)
            print(f"Essai arrete avant la fin (dernier etat a t = {self.ts:.1f} s sur {self.decor.duree:.1f} s).", flush=True)
        if self.envoyer_statique or now - self.t_stat > 1.0:                # le decor est renvoye a 1 Hz (RViz peut s'ouvrir apres)
            self.pub.publish(self.conv.tableau(self.static_specs, effacer_tout=self.envoyer_statique))
            self.envoyer_statique, self.t_stat = False, now
        if self.pose is not None:
            self.pub.publish(self.conv.tableau(self.decor.dynamique(self.pose, self.trace.pts, self.ligne, self.perturbe, self.fini, self.evenements)))
        if not self.pret_affiche and self.pose is not None and self.a.depart and self.wait_go:
            self.pret_affiche = True
            print("\n" + "=" * 70 + "\n PRET : trajectoire et robot affiches dans RViz.\n"
                  " Une main sur le Ctrl+C du terminal du noeud, puis Entree = depart.\n" + "=" * 70 + "\n", flush=True)

    def lecture(self):
        """Rejeu / previsu : fait avancer le robot le long de la serie et dessine la trace."""
        now = time.monotonic()
        if not getattr(self, "parti", True):                           # --attendre : rien ne bouge avant Entree
            self.t_prec = now
            return
        dt, self.t_prec = now - self.t_prec, now
        s, d = self.serie, self.decor
        self.t_lect += dt * self.a.vitesse
        if self.t_lect < 1.0:                                          # 1 s d'immobilite : on voit la scene prete
            return
        t = self.t_lect - 1.0
        fin = s.t[-1]
        tt = min(t, fin)
        x, y, ph = interp(s, tt)
        self.pose = d.pose_carte(x, y, ph)
        k = bisect_right(s.t, tt)
        while self.n_trace < k:
            xm, ym, _ = d.pose_carte(s.x[self.n_trace], s.y[self.n_trace], 0.0)
            self.trace.ajouter(xm, ym)
            self.n_trace += 1
        i = max(0, k - 1)
        self._maj_perturbe(d.perturbation_a(tt))
        self.ligne = ligne_etat(tt, s.e[i], "TRACK", self.perturbe, d.pert, d.tours(tt), d.mot_tour)
        self.fini = t >= fin
        if self.fini:
            self.perturbe = False
            self.ligne = ligne_fin(sum(s.e) / len(s.e), max(s.e))
        if t > fin + 3.0:
            if self.a.boucle:
                self.t_lect, self.trace, self.n_trace, self.fini, self.evenements = 0.0, Trace(), 0, False, []
                self.conv.oublier_trace()
            else:
                self.serie = None
                print("fin du rejeu (Ctrl+C pour quitter).", flush=True)


def attendre_entree(file):
    def run():
        while True:
            try:
                ligne = sys.stdin.readline()
            except Exception:                                          # noqa: BLE001
                return
            if ligne == "":
                return
            file.put(("entree", ligne.strip()))
    threading.Thread(target=run, daemon=True).start()


def lancer_rviz(chemin):
    """Ouvre rviz2 avec le fichier de configuration. -> processus ou None."""
    from shutil import which
    if which("rviz2") is None:
        print("rviz2 introuvable (sudo apt install ros-humble-rviz2, ou l'ouvrir a la main : rviz2 -d " + chemin + ")", flush=True)
        return None
    log = open("rviz2.log", "w")
    p = subprocess.Popen(["rviz2", "-d", chemin], stdout=log, stderr=subprocess.STDOUT)
    for _ in range(30):                                   # RViz qui plante au demarrage : on le dit au lieu d'annoncer « ouvert »
        time.sleep(0.1)
        if p.poll() is not None:
            break
    if p.poll() is not None:
        log.flush()
        try:
            fin = open("rviz2.log").read().strip().splitlines()[-12:]
        except OSError:
            fin = []
        print(f"!! RViz2 s'est ferme des le demarrage (code {p.returncode}). Fin de rviz2.log :", flush=True)
        for ligne in fin:
            print("   " + ligne, flush=True)
        try:
            tout = open("rviz2.log").read()
        except OSError:
            tout = ""
        if "OpenGL" in tout or "GLX" in tout:
            print("!! Cause probable : RViz n'obtient pas de contexte OpenGL (pilote graphique / session). Essai : "
                  "LIBGL_ALWAYS_SOFTWARE=1 python3 rviz_suivi.py   (rendu logiciel, plus lent mais fiable)", flush=True)
        print("!! Le visualiseur continue SANS RViz (rien n'est affiche, rien n'est commande). "
              "Essai a la main dans un autre terminal : rviz2 -d " + chemin, flush=True)
        return None
    print(f"RViz2 ouvert (configuration {chemin}, messages dans rviz2.log).", flush=True)
    return p


def fermer_rviz(p):
    if p is None or p.poll() is not None:
        return
    try:
        p.send_signal(signal.SIGINT)
        p.wait(timeout=4.0)
    except Exception:                                                  # noqa: BLE001
        try:
            p.kill()
        except Exception:                                              # noqa: BLE001
            pass


def main():
    a, ros_params = parse()
    if a.diag_modele:
        print("Emplacements de l'URDF essayes :")
        for p in candidats_urdf(a.urdf):
            print(("  trouve   " if os.path.isfile(p) else "  absent   ") + p)
        chemin = (a.urdf if a.urdf and os.path.isfile(a.urdf) else None) or trouver_urdf()
        if chemin:
            try:
                d = diagnostic_urdf(chemin)
                print(f"URDF lu : {chemin}\n  {len(d['liens'])} liens : {', '.join(map(str, d['liens']))}")
                print("  joints (parent -> enfant) : " + ", ".join(f"{p}->{c}" for p, c in d["joints"]))
                print("  visuels : " + ", ".join(f"{n}:{g}" for n, g in d["visuels"]))
                x, n = urdf_sans_lidar(chemin)
                print(f"  description sans lidar : {n} element(s) retire(s) du lien base_scan ({len(x)} caracteres)")
            except (ET.ParseError, OSError) as ex:
                print("URDF illisible :", ex)
        pieces, source = charger_modele(a.avec_lidar, a.urdf)
        print("Modele par marqueurs :", source)
        for p in pieces:
            print("  piece", p["nom"], p.get("mesh", p["type"]), "x,y,z =", [round(float(v), 3) for v in p["T"][:3, 3]])
        return
    temps_reel = not (a.rejouer or a.previsu)
    if a.robotmodel and not temps_reel:
        raise SystemExit("--robotmodel : temps reel seulement (le robot reel publie la TF ; rejeu et previsu n'en ont pas)")
    if a.robotmodel and a.marqueurs:
        raise SystemExit("--robotmodel et --marqueurs s'excluent")
    a.robotmodel = a.robotmodel or (temps_reel and not a.marqueurs)          # temps reel : RobotModel par defaut
    if a.ecrire_config:
        open(a.ecrire_config, "w").write(config_rviz(a.arene, a.vue, robotmodel=a.robotmodel, zoom=a.zoom))
        print("configuration RViz ecrite :", a.ecrire_config, " -> rviz2 -d", a.ecrire_config)
        return
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from visualization_msgs.msg import Marker, MarkerArray
    from geometry_msgs.msg import Point, TransformStamped
    from tf2_msgs.msg import TFMessage
    from std_msgs.msg import ColorRGBA
    M = dict(Marker=Marker, MarkerArray=MarkerArray, Point=Point, TransformStamped=TransformStamped, TFMessage=TFMessage, ColorRGBA=ColorRGBA,
             qos_cfg=QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE),
             qos_statique=QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    a.description_xml = None
    if a.robotmodel:
        pieces = []
        chemin = (a.urdf if a.urdf and os.path.isfile(a.urdf) else None) or trouver_urdf()
        if chemin and not a.avec_lidar:
            try:
                a.description_xml, n = urdf_sans_lidar(chemin)
                source = f"RobotModel de RViz : URDF {chemin}, lidar retire ({n} element(s)), position par la TF du robot reel"
            except (ET.ParseError, OSError) as ex:
                print(f"URDF {chemin} illisible ({ex})", flush=True)
        if a.description_xml is None:
            source = ("RobotModel de RViz avec le /robot_description publie par le robot ; le lidar n'est PAS retire "
                      "(le decocher a la main : RobotModel > Links > base_scan)" + ("" if chemin or a.avec_lidar else " ; URDF local introuvable"))
    else:
        pieces, source = charger_modele(a.avec_lidar, a.urdf)
    open(a.config_rviz, "w").write(config_rviz(a.arene, a.vue, robotmodel=a.robotmodel, zoom=a.zoom,
                                               desc="/suivi/robot_description" if a.description_xml else "/robot_description"))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("rviz_suivi")
    rviz = None if a.sans_rviz else lancer_rviz(a.config_rviz)
    appli = Appli(a, node, ros_params, M, pieces, source)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        fermer_rviz(rviz)
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:                                              # noqa: BLE001
            pass


if __name__ == "__main__":
    main()

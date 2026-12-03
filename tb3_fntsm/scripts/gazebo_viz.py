#!/usr/bin/env python3
"""
gazebo_viz.py - le TurtleBot dans GAZEBO et le TurtleBot REEL, en meme temps, sur le meme parcours.

Dans la scene Gazebo (meme design que live_view.py) :
  - le parcours est DESSINE D'AVANCE sur le sol (ruban gris) ; il ne change de couleur QUE si un robot le suit : chaque
    troncon passe du vert au rouge (erreur de position) au passage du robot, en TEMPS REEL, et redevient gris a chaque tour ;
  - deux voies : la voie exterieure est coloree par le robot REEL, la voie interieure par le robot GAZEBO ;
  - robot GAZEBO (vert d'eau) : un vrai TurtleBot3 simule par la physique de Gazebo (plugin diff_drive), pilote par le MEME
    tracking_node.py (memes parametres, lus sur le noeud reel) qui lit /sim/odom et ecrit /sim/cmd_vel ;
  - robot REEL (bleu) : recopie en direct de la pose du vrai robot (/odom) par /set_entity_state ;
  - perturbation marquee dans la scene : poteau orange a boule = debut, poteau a cube = fin (un seul poteau pour un choc court),
    arc orange sous le parcours, disque orange sous un robot tant qu'elle agit ; reperes au sol : --marque tapis:0.30,0.30.

DEPART SIMULTANE : les deux noeuds de suivi attendent le signal /tracking/go (parametre wait_go:=true). Quand la scene est
prete, ce script affiche « Entree = depart » ; a la touche Entree il verifie que le noeud simule ne peut pas commander le vrai
robot, puis envoie /tracking/go : le robot reel et le robot Gazebo partent au meme instant.

SECURITE : le noeud simule tourne en tracking_node_sim, avec /cmd_vel -> /sim/cmd_vel et /odom -> /sim/odom ; le plugin de
conduite du robot Gazebo est dans /sim ; rien de Gazebo ne lit ni n'ecrit /cmd_vel ni /odom du vrai robot. Le script le
verifie avant le depart et refuse de partir sinon.

Usage (terminal 1 : bash lancer_gazebo.sh ; chaque terminal : source ~/projet_fntsm/env.sh)
  python3 gazebo_viz.py --reel --sim                  # terminal 2 : visualiseur + robot Gazebo (a lancer AVANT le noeud reel)
  python3 tracking_node.py --ros-args ... -p viz:=true -p wait_go:=true     # terminal 3 : meme commande que d'habitude
  puis Entree dans le terminal 2 : depart des deux robots
Essai a blanc, SANS robot reel (verifier Gazebo et le robot simule avant d'aller au laboratoire) :
  python3 gazebo_viz.py --sim --campagne gain_w:fntsm_dob                  # puis Entree : le TurtleBot de Gazebo suit le parcours
Sans robot Gazebo :
  python3 gazebo_viz.py --previsu --campagne gain_w:fntsm_dob              # jumeau numerique seul (modele identifie), avant l'essai
  python3 gazebo_viz.py --reel --jumeau                                    # robot reel + jumeau, noeud avec -p viz:=true
  python3 gazebo_viz.py --rejouer essai1.csv --campagne gain_w:fntsm_dob --jumeau    # rejeu d'un log
Options : --vitesse 2, --boucle (previsu / rejeu), --echelle 30 (mm = rouge), --mesure ecart, --marque nom:x,y, --largeur 0.03
Verification des SDF sans Gazebo ni ROS : --ecrire-sdf DOSSIER --sim --campagne cas:config  (ou --previsu / --rejouer), puis  gz sdf -k fichier
Monde : python3 gazebo_viz.py --ecrire-monde monde_suivi.world [--arene 1.6] [--vue incline|haut]
"""
import argparse
import json
import math
import os
import queue
import signal
import subprocess
import sys
import tempfile
import threading
import time
from bisect import bisect_right
from collections import deque

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from live_view import (Serie, lire_csv, periode_et_chemin, pert_depuis_params, texte_pert, vir,   # noqa: E402
                       titre_essai, LABEL_CFG, lancer_jumeau, parse_marques)
from jumeau import campagne_params                                                                 # noqa: E402

# Couleurs (memes teintes que live_view.py), en RVB 0..1
ORANGE = (0.851, 0.467, 0.024)
BLEU = (0.114, 0.306, 0.847)
SARCELLE = (0.059, 0.463, 0.431)
GRIS_TRACE = (0.62, 0.64, 0.69)
SOMBRE = (0.12, 0.13, 0.15)
# RdYlGn inversee (11 classes), vert -> jaune -> rouge, comme la barre de couleur de live_view.py
_STOPS = [(0, 104, 55), (26, 152, 80), (102, 189, 99), (166, 217, 106), (217, 239, 139), (255, 255, 191),
          (254, 224, 139), (253, 174, 97), (244, 109, 67), (215, 48, 39), (165, 0, 38)]


def couleur(val_mm, echelle):
    """Erreur (mm) -> RVB 0..1 : 0 = vert, echelle = rouge."""
    u = min(max(val_mm / echelle, 0.0), 1.0) * (len(_STOPS) - 1)
    i = min(int(u), len(_STOPS) - 2)
    a, b, f = _STOPS[i], _STOPS[i + 1], u - i
    return tuple(((a[k] + (b[k] - a[k]) * f) / 255.0) for k in range(3))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------------------------------------------
# SDF : briques de base (Gazebo Classic 11, SDF 1.6) - tout est visuel, sans collision
# ---------------------------------------------------------------------------------------------------------------
def n5(v):
    return f"{v:.5f}"


def _mat(rgb, emis=0.25, plat=False):
    """plat : couleur emissive pure, independante de l'eclairage (le dessin garde exactement la couleur voulue, sans
    saturer en blanc). Sinon : objet 3D eclaire (ambiante/diffuse a 70 % + emissive faible)."""
    r, g, b = rgb
    if plat:
        return (f"<material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse><specular>0 0 0 1</specular>"
                f"<emissive>{n5(r)} {n5(g)} {n5(b)} 1</emissive></material>")
    k = 0.7
    return (f"<material><ambient>{n5(r * k)} {n5(g * k)} {n5(b * k)} 1</ambient><diffuse>{n5(r * k)} {n5(g * k)} {n5(b * k)} 1</diffuse>"
            f"<specular>0.05 0.05 0.05 1</specular><emissive>{n5(r * emis)} {n5(g * emis)} {n5(b * emis)} 1</emissive></material>")


def v_boite(nom, x, y, z, lx, ly, lz, yaw, rgb, emis=0.25, transp=0.0, plat=False):
    return (f'<visual name="{nom}"><pose>{n5(x)} {n5(y)} {n5(z)} 0 0 {n5(yaw)}</pose><cast_shadows>false</cast_shadows>'
            f"<transparency>{n5(transp)}</transparency><geometry><box><size>{n5(lx)} {n5(ly)} {n5(lz)}</size></box></geometry>"
            f"{_mat(rgb, emis, plat)}</visual>")


def v_cyl(nom, x, y, z, r, h, rgb, emis=0.25, transp=0.0, roll=0.0, plat=False):
    return (f'<visual name="{nom}"><pose>{n5(x)} {n5(y)} {n5(z)} {n5(roll)} 0 0</pose><cast_shadows>false</cast_shadows>'
            f"<transparency>{n5(transp)}</transparency><geometry><cylinder><radius>{n5(r)}</radius><length>{n5(h)}</length>"
            f"</cylinder></geometry>{_mat(rgb, emis, plat)}</visual>")


def v_sphere(nom, x, y, z, r, rgb, emis=0.25, transp=0.0, plat=False):
    return (f'<visual name="{nom}"><pose>{n5(x)} {n5(y)} {n5(z)} 0 0 0</pose><cast_shadows>false</cast_shadows>'
            f"<transparency>{n5(transp)}</transparency><geometry><sphere><radius>{n5(r)}</radius></sphere></geometry>"
            f"{_mat(rgb, emis, plat)}</visual>")


def modele(nom, visuels, cinematique=False):
    """Un modele a un seul lien. statique (decor) ou cinematique sans gravite (robots deplaces par /set_entity_state)."""
    if cinematique:
        corps = '<static>false</static><link name="corps"><gravity>false</gravity><kinematic>true</kinematic>'
    else:
        corps = '<static>true</static><link name="corps">'
    return ('<?xml version="1.0"?><sdf version="1.6"><model name="' + nom + '">' + corps + "".join(visuels)
            + "</link></model></sdf>")


def segment(nom, a, b, largeur, z, ep, rgb, emis=0.0, transp=0.0, recouvre=1.12):
    """Boite posee a plat entre les points a et b (m, repere monde)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    return v_boite(nom, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, z, max(math.hypot(dx, dy), 1e-4) * recouvre, largeur, ep,
                   math.atan2(dy, dx), rgb, emis, transp, plat=True)


def sdf_ruban(nom, Q, largeur, z, ep, rgb, emis=0.0, transp=0.0, ids=None, ferme=True):
    """Ruban le long de la trajectoire Q (N x 2) : un segment entre deux indices consecutifs de ids
    (ferme : le dernier rejoint le premier). Sans ids : tous les points."""
    ids = list(range(len(Q))) if ids is None else list(ids)
    paires = list(zip(ids, ids[1:] + ([ids[0]] if ferme else [])))
    vis = [segment(f"s{k}", Q[i], Q[j], largeur, z, ep, rgb, emis, transp, 1.25) for k, (i, j) in enumerate(paires)]
    return modele(nom, vis)


def sdf_segment_peint(nom, a, b, largeur, rgb):
    return modele(nom, [segment("s", a, b, largeur, 0.0045, 0.004, rgb, 0.0, 0.0, 1.15)])


def sdf_poteau(nom, x, y, forme, rgb=ORANGE):
    """Marqueur de perturbation : poteau + disque au sol + (boule = debut | cube = fin | grosse boule = choc)."""
    vis = [v_cyl("pied", x, y, 0.003, 0.045, 0.004, rgb, 0.0, 0.35, plat=True), v_cyl("mat", x, y, 0.085, 0.006, 0.17, rgb, 0.4)]
    if forme == "debut":
        vis.append(v_sphere("tete", x, y, 0.19, 0.03, rgb, 0.4))
    elif forme == "fin":
        vis.append(v_boite("tete", x, y, 0.19, 0.05, 0.05, 0.05, math.pi / 4, rgb, 0.4))
    else:                                                       # choc court
        vis.append(v_sphere("tete", x, y, 0.2, 0.045, rgb, 0.4))
    return modele(nom, vis)


def sdf_repere(nom, x, y, cote=0.20):
    """Repere pose au sol (tapis, seuil...) : dalle orange translucide + cadre."""
    vis = [v_boite("dalle", x, y, 0.004, cote, cote, 0.006, 0.0, ORANGE, 0.0, 0.45, plat=True)]
    for k, (dx, dy, lx, ly) in enumerate([(0, cote / 2, cote, 0.012), (0, -cote / 2, cote, 0.012),
                                           (cote / 2, 0, 0.012, cote), (-cote / 2, 0, 0.012, cote)]):
        vis.append(v_boite(f"bord{k}", x + dx, y + dy, 0.008, lx, ly, 0.012, 0.0, ORANGE, 0.0, plat=True))
    return modele(nom, vis)


def sdf_halo(nom):
    return modele(nom, [v_cyl("disque", 0.0, 0.0, 0.006, 0.115, 0.004, ORANGE, 0.0, 0.30, plat=True)], cinematique=True)


def sdf_robot(nom, rgb, transp, gros=1.0):
    """TurtleBot3 Burger schematique (origine = milieu de l'essieu, au sol, x vers l'avant), sans physique : copie
    cinematique deplacee par /set_entity_state. gros > 1 : un peu plus grosse (evite le scintillement quand elle recouvre
    le robot Gazebo)."""
    t, g = transp, gros
    vis = [
        v_boite("base", -0.032, 0, 0.045, 0.140 * g, 0.140 * g, 0.050 * g, 0.0, rgb, 0.30, t),
        v_boite("pont", -0.032, 0, 0.090, 0.120 * g, 0.120 * g, 0.012 * g, 0.0, (0.25, 0.27, 0.30), 0.3, t),
        v_cyl("lds", -0.032, 0, 0.125, 0.035 * g, 0.040 * g, SOMBRE, 0.2, t),
        v_cyl("roue_g", 0.0, 0.080, 0.033, 0.033 * g, 0.018 * g, SOMBRE, 0.2, t, roll=math.pi / 2),
        v_cyl("roue_d", 0.0, -0.080, 0.033, 0.033 * g, 0.018 * g, SOMBRE, 0.2, t, roll=math.pi / 2),
        v_sphere("roulette", -0.081, 0, 0.012, 0.012 * g, SOMBRE, 0.2, t),
        v_boite("nez", 0.022, 0, 0.074, 0.030 * g, 0.090 * g, 0.010 * g, 0.0, (0.97, 0.97, 0.97), 0.4, t),     # repere de l'avant
    ]
    return modele(nom, vis, cinematique=True)


def sdf_tb3_sim(nom="tb3_sim", ns="/sim", rgb=SARCELLE):
    """TurtleBot3 Burger SIMULE par la physique de Gazebo : base, deux roues motrices, roulette, plugin diff_drive.
    Cotes du Burger (empattement 0,160 m, roues de 0,066 m). Origine = milieu de l'essieu, au sol. Le plugin lit
    ns/cmd_vel et publie ns/odom (topics ABSOLUS dans /sim : jamais ceux du vrai robot), sans publier de TF."""
    k = 0.7

    def col(c):
        return (f"<ambient>{n5(c[0] * k)} {n5(c[1] * k)} {n5(c[2] * k)} 1</ambient>"
                f"<diffuse>{n5(c[0] * k)} {n5(c[1] * k)} {n5(c[2] * k)} 1</diffuse><specular>0.05 0.05 0.05 1</specular>"
                f"<emissive>{n5(c[0] * 0.3)} {n5(c[1] * 0.3)} {n5(c[2] * 0.3)} 1</emissive>")
    mu = "<surface><friction><ode><mu>100000.0</mu><mu2>100000.0</mu2><fdir1>0 0 1</fdir1></ode></friction></surface>"
    cyl_roue = "<cylinder><radius>0.033</radius><length>0.018</length></cylinder>"

    def roue(n, y):
        return (f'<link name="{n}"><pose>0 {y} 0.033 -1.5708 0 0</pose>'
                "<inertial><mass>0.0285</mass><inertia><ixx>1.1e-05</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1.1e-05</iyy>"
                "<iyz>0</iyz><izz>2.07e-05</izz></inertia></inertial>"
                f'<collision name="c"><geometry>{cyl_roue}</geometry>{mu}</collision>'
                f'<visual name="v"><cast_shadows>false</cast_shadows><geometry>{cyl_roue}</geometry>'
                f"<material>{col(SOMBRE)}</material></visual></link>")

    def vis(n, pose, geo, c):
        return (f'<visual name="{n}"><pose>{pose}</pose><cast_shadows>false</cast_shadows><geometry>{geo}</geometry>'
                f"<material>{col(c)}</material></visual>")
    base = ('<link name="base_link"><pose>0 0 0.010 0 0 0</pose>'
            "<inertial><pose>-0.032 0 0.070 0 0 0</pose><mass>0.8257</mass><inertia><ixx>0.0022</ixx><ixy>0</ixy><ixz>0</ixz>"
            "<iyy>0.0021</iyy><iyz>0</iyz><izz>0.0020</izz></inertia></inertial>"
            '<collision name="c"><pose>-0.032 0 0.070 0 0 0</pose><geometry><box><size>0.140 0.140 0.143</size></box></geometry></collision>'
            + vis("base", "-0.032 0 0.035 0 0 0", "<box><size>0.140 0.140 0.050</size></box>", rgb)
            + vis("pont", "-0.032 0 0.080 0 0 0", "<box><size>0.120 0.120 0.012</size></box>", (0.25, 0.27, 0.30))
            + vis("lds", "-0.032 0 0.115 0 0 0", "<cylinder><radius>0.035</radius><length>0.040</length></cylinder>", SOMBRE)
            + vis("nez", "0.022 0 0.064 0 0 0", "<box><size>0.030 0.090 0.010</size></box>", (0.97, 0.97, 0.97))
            + "</link>")
    roulette = ('<link name="caster_back_link"><pose>-0.081 0 0.006 -1.5708 0 0</pose>'
                "<inertial><mass>0.001</mass><inertia><ixx>1e-05</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-05</iyy><iyz>0</iyz>"
                "<izz>1e-05</izz></inertia></inertial>"
                '<collision name="c"><geometry><sphere><radius>0.005</radius></sphere></geometry>'
                "<surface><friction><ode><mu>0</mu><mu2>0</mu2><slip1>1.0</slip1><slip2>1.0</slip2></ode></friction></surface>"
                "</collision></link>")

    def art(n, enfant):
        return (f'<joint name="{n}" type="revolute"><parent>base_link</parent><child>{enfant}</child>'
                "<axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>")
    plugin = (f'<plugin name="tb3_sim_diff_drive" filename="libgazebo_ros_diff_drive.so"><ros><namespace>{ns}</namespace></ros>'
              "<update_rate>50</update_rate><left_joint>wheel_left_joint</left_joint><right_joint>wheel_right_joint</right_joint>"
              "<wheel_separation>0.160</wheel_separation><wheel_diameter>0.066</wheel_diameter>"
              "<max_wheel_torque>20</max_wheel_torque><max_wheel_acceleration>1.0</max_wheel_acceleration>"
              f"<command_topic>{ns}/cmd_vel</command_topic><odometry_topic>{ns}/odom</odometry_topic>"
              "<publish_odom>true</publish_odom><publish_odom_tf>false</publish_odom_tf><publish_wheel_tf>false</publish_wheel_tf>"
              "<odometry_frame>odom</odometry_frame><robot_base_frame>base_link</robot_base_frame></plugin>")
    return ('<?xml version="1.0"?><sdf version="1.6"><model name="' + nom + '"><static>false</static>' + base
            + roue("wheel_left_link", 0.080) + roue("wheel_right_link", -0.080) + roulette
            + art("wheel_left_joint", "wheel_left_link") + art("wheel_right_joint", "wheel_right_link")
            + '<joint name="caster_joint" type="fixed"><parent>base_link</parent><child>caster_back_link</child></joint>'
            + plugin + "</model></sdf>")


# ---------------------------------------------------------------------------------------------------------------
# Monde : sol quadrille, arene, camera (fichier .world pour gazebo_ros)
# ---------------------------------------------------------------------------------------------------------------
def monde_sdf(arene=1.6, vue="incline", pas=0.25):
    h = arene / 2.0
    n = int(h / pas)
    lignes = []
    for k in range(-n, n + 1):
        majeur = abs(k * pas - round(k * pas / 0.5) * 0.5) < 1e-9
        rgb, l = ((0.58, 0.60, 0.65), 0.006) if majeur else ((0.76, 0.78, 0.82), 0.003)
        lignes.append(v_boite(f"gx{k}", k * pas, 0, 0.0008, l, 2 * h, 0.0016, 0.0, rgb, plat=True))
        lignes.append(v_boite(f"gy{k}", 0, k * pas, 0.0008, 2 * h, l, 0.0016, 0.0, rgb, plat=True))
    bord = [v_boite("n", 0, h, 0.025, 2 * h + 0.03, 0.03, 0.05, 0.0, (0.30, 0.33, 0.38), 0.2),
            v_boite("s", 0, -h, 0.025, 2 * h + 0.03, 0.03, 0.05, 0.0, (0.30, 0.33, 0.38), 0.2),
            v_boite("e", h, 0, 0.025, 0.03, 2 * h + 0.03, 0.05, 0.0, (0.30, 0.33, 0.38), 0.2),
            v_boite("o", -h, 0, 0.025, 0.03, 2 * h + 0.03, 0.05, 0.0, (0.30, 0.33, 0.38), 0.2)]
    # repere du monde : axe x rouge, axe y vert, a l'origine (= centre de la trajectoire)
    axes = [v_boite("axe_x", 0.06, 0, 0.0014, 0.12, 0.008, 0.002, 0.0, (0.85, 0.20, 0.20), plat=True),
            v_boite("axe_y", 0, 0.06, 0.0014, 0.008, 0.12, 0.002, 0.0, (0.20, 0.65, 0.30), plat=True)]
    if vue == "haut":
        cam = f"0 0 {n5(max(2.4, 1.9 * arene))} 0 1.5708 1.5708"
    else:
        cam = f"0 {n5(-1.0 * arene - 0.2)} {n5(0.9 * arene + 0.2)} 0 0.72 1.5708"

    def _m(nom, vis):
        return f'<model name="{nom}"><static>true</static><link name="corps">' + "".join(vis) + "</link></model>"
    sol = ('<model name="sol"><static>true</static><link name="corps"><collision name="c"><geometry><plane><normal>0 0 1</normal>'
           '<size>12 12</size></plane></geometry></collision><visual name="v"><cast_shadows>false</cast_shadows><geometry><plane>'
           '<normal>0 0 1</normal><size>12 12</size></plane></geometry>' + _mat((0.93, 0.94, 0.96), plat=True) + "</visual></link></model>")
    return ('<?xml version="1.0"?>\n<sdf version="1.6">\n<world name="suivi">\n'
            "<gravity>0 0 -9.8</gravity>\n"
            '<physics type="ode"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor>'
            "<real_time_update_rate>1000</real_time_update_rate></physics>\n"
            "<scene><ambient>0.4 0.4 0.4 1</ambient><background>0.95 0.96 0.98 1</background><shadows>false</shadows>"
            "<grid>false</grid></scene>\n"
            '<light name="soleil" type="directional"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>'
            "<diffuse>0.6 0.6 0.6 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>-0.3 0.2 -1</direction></light>\n"
            '<plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so"><ros><namespace>/</namespace></ros>'
            "<update_rate>1.0</update_rate></plugin>\n"
            + sol + "\n" + _m("grille", lignes) + "\n" + _m("arene", bord) + "\n" + _m("repere", axes) + "\n"
            + f'<gui><camera name="user_camera"><pose>{cam}</pose><view_controller>orbit</view_controller>'
              "<projection_type>perspective</projection_type></camera></gui>\n</world>\n</sdf>\n")


# ---------------------------------------------------------------------------------------------------------------
# Logique de peinture (sans ROS, sans Gazebo) : meme algorithme que Carte dans live_view.py
# ---------------------------------------------------------------------------------------------------------------
class Trace:
    def __init__(self, P, per, mesure="erreur"):
        self.P, self.per, self.mesure = np.asarray(P, float), float(per), mesure
        self.N = len(self.P)
        self.W = max(5, self.N // 8)
        self.tour, self.last = 0, None

    def _ecart(self, idx, x, y):
        A, B = self.P[idx], self.P[(idx + 1) % self.N]
        AB, AP = B - A, np.array([x, y]) - A
        u = np.clip((AP * AB).sum(1) / np.maximum((AB * AB).sum(1), 1e-12), 0.0, 1.0)
        return float(np.min(np.hypot(*(AP - u[:, None] * AB).T)))

    def echantillon(self, t, x, y, e):
        """-> (nouveau_tour, [indices de points atteints], valeur en mm)."""
        tour = int(t // self.per)
        nouveau = tour != self.tour
        if nouveau:
            self.tour, self.last = tour, None
        k = int(((t % self.per) / self.per) * self.N) % self.N
        idx = (k + np.arange(-self.W, self.W + 1)) % self.N
        j = int(idx[np.argmin((self.P[idx, 0] - x) ** 2 + (self.P[idx, 1] - y) ** 2)])
        val = 1000.0 * self._ecart(idx, x, y) if self.mesure == "ecart" else e
        if self.last is None or j == self.last:
            cells = [j]
        else:
            d = (j - self.last) % self.N
            cells = [(self.last + q) % self.N for q in range(1, d + 1)] if d <= self.W else [j]
        self.last = j
        return nouveau, cells, val



# ---------------------------------------------------------------------------------------------------------------
# Repere canonique : origine au depart de la trajectoire, axe x = cap de depart.
# Chaque robot (reel, Gazebo) a son propre repere odom ; on les ramene tous deux dans ce repere commun, donc la meme
# trajectoire se superpose dans la scene quelle que soit la pose de depart de chaque robot.
# ---------------------------------------------------------------------------------------------------------------
def canon(depart, x, y, phi=0.0):
    sx, sy, sp = depart
    c, s = math.cos(sp), math.sin(sp)
    dx, dy = x - sx, y - sy
    return c * dx + s * dy, -s * dx + c * dy, wrap(phi - sp)


class Voie:
    """Une voie du parcours : ruban gris dessine d'avance, troncons colores au passage d'UN robot (jamais avant)."""

    def __init__(self, gz, nom, Q, P, per, G, largeur, echelle, mesure):
        self.gz, self.nom, self.Q, self.N = gz, nom, np.asarray(Q, float), len(Q)
        self.G, self.largeur, self.echelle = G, largeur, echelle
        self.P, self.per, self.mesure = P, per, mesure
        self.base = "chemin" if nom is None else f"chemin_{nom}"
        self.trace = Trace(P, per, mesure)
        self.peints, self.tour_peint = {}, 0

    def init(self):
        self.peints, self.tour_peint = {}, 0
        self.trace = Trace(self.P, self.per, self.mesure)
        self.gz.spawn(self.base, sdf_ruban(self.base, self.Q, self.largeur, 0.003, 0.002, GRIS_TRACE, 0.5,
                                           ids=list(range(0, self.N, self.G))))

    def effacer(self):
        for nom in self.peints.values():
            self.gz.delete(nom)
        self.peints = {}

    def peindre(self, t, x, y, e):
        nouveau, cells, val = self.trace.echantillon(t, x, y, e)
        if nouveau:
            self.effacer()
            self.tour_peint = self.trace.tour
        rgb = couleur(val, self.echelle)
        for j in cells:
            g = j // self.G
            if g in self.peints:
                continue
            a, b = self.Q[g * self.G], self.Q[((g + 1) * self.G) % self.N]
            nom = f"peint_{self.base}_{self.tour_peint}_{g}"
            self.peints[g] = nom
            self.gz.spawn(nom, sdf_segment_peint(nom, a, b, self.largeur * 0.9, rgb))


class Scene:
    """Construit la scene dans Gazebo (via gz : spawn / delete / pose) et la fait vivre.
    sources_peintes : robots qui colorent le parcours, ("reel", "sim") = deux voies, sinon une seule voie.
    fantomes        : robots cinematiques (copies d'une pose connue) : "reel" et/ou "jumeau".
    avec_sim        : un vrai TurtleBot3 physique (modele tb3_sim, plugin diff_drive) est present."""

    NOMS_FIXES = ["chemin", "chemin_reel", "chemin_sim", "chemin_jumeau", "zone", "marq_debut", "marq_fin", "marq_choc",
                  "jumeau", "reel", "tb3_sim", "halo_jumeau", "halo_reel", "halo_sim"] + [f"marq_{i}" for i in range(10)]

    def __init__(self, gz, cfg, echelle=30.0, mesure="erreur", largeur=0.03, sources_peintes=("reel",),
                 fantomes=("reel",), avec_sim=False):
        self.gz, self.cfg, self.echelle, self.largeur = gz, cfg, echelle, largeur
        self.depart = tuple(cfg.get("start") or (0.0, 0.0, 0.0))
        P = np.asarray(cfg["path"], float)
        Pc = np.array([canon(self.depart, p[0], p[1])[:2] for p in P])
        self.c = (Pc.min(0) + Pc.max(0)) / 2.0                        # la trajectoire est centree sur l'origine du monde
        self.Q = Pc - self.c
        self.N, self.per = len(P), float(cfg["periode"])
        self.G = max(1, -(-self.N // 72))                             # points par troncon peint (~72 troncons par tour)
        self.pert = cfg.get("pert") or {}
        self.sources_peintes = tuple(sources_peintes)
        self.fantomes, self.avec_sim = tuple(fantomes), bool(avec_sim)
        self.halos = list(self.fantomes) + (["sim"] if avec_sim else [])
        self.halo_actif = {}
        self.voies = {}
        if len(self.sources_peintes) == 2:                            # deux voies cote a cote : la 1re a droite, la 2e a gauche
            T = np.roll(self.Q, -1, 0) - np.roll(self.Q, 1, 0)
            T = T / np.maximum(np.hypot(T[:, 0], T[:, 1]), 1e-9)[:, None]
            Nd = np.column_stack([T[:, 1], -T[:, 0]])
            lw = largeur * 0.8
            off = (lw + 0.003) / 2.0
            for nom, signe in zip(self.sources_peintes, (+1.0, -1.0)):
                self.voies[nom] = Voie(gz, nom, self.Q + signe * off * Nd, Pc, self.per, self.G, lw, echelle, mesure)
        else:
            for nom in self.sources_peintes:
                self.voies[nom] = Voie(gz, None, self.Q, Pc, self.per, self.G, largeur, echelle, mesure)

    # --- repere canonique -> monde de Gazebo
    def monde(self, x, y):
        return x - self.c[0], y - self.c[1]

    def _pt(self, t):
        return int(((t % self.per) / self.per) * self.N) % self.N

    def init(self, pose_sim=None):
        """pose_sim : (x, y, phi) canonique de depart du robot Gazebo (modele physique)."""
        gz = self.gz
        for nom in sorted(set(gz.exist) | set(self.NOMS_FIXES) | set(gz.restes("peint_"))):   # repart d'une scene propre
            gz.delete(nom)
        gz.barriere()
        gz.exist.clear()
        for v in self.voies.values():
            v.init()
        p, duree = self.pert, float(self.cfg["duree"])
        if p.get("actif"):
            t0, t1 = float(p["t0"]), float(p["t1"])
            off = lambda i: self.Q[i] + 0.12 * self.Q[i] / max(float(np.hypot(*self.Q[i])), 1e-3)     # poteau 12 cm vers l'exterieur
            i0 = self._pt(t0)
            if t1 - t0 < 3.0:
                gz.spawn("marq_choc", sdf_poteau("marq_choc", *off(i0), "choc"))
            else:
                gz.spawn("marq_debut", sdf_poteau("marq_debut", *off(i0), "debut"))
                if t1 < duree:
                    i1 = self._pt(t1)
                    gz.spawn("marq_fin", sdf_poteau("marq_fin", *off(i1), "fin"))
                    if t1 - t0 < self.per:
                        arc = [(i0 + q) % self.N for q in range(((i1 - i0) % self.N) + 1)]
                        ids = arc[::self.G] + ([arc[-1]] if (len(arc) - 1) % self.G else [])
                        if len(ids) >= 2:
                            gz.spawn("zone", sdf_ruban("zone", self.Q, 0.09, 0.001, 0.002, ORANGE, 0.5, 0.55, ids=ids, ferme=False))
        for k, (nom, (mx, my)) in enumerate(self.cfg.get("marques", [])[:10]):
            x, y = self.monde(*canon(self.depart, mx, my)[:2])
            gz.spawn(f"marq_{k}", sdf_repere(f"marq_{k}", x, y))
        for nom in self.halos:
            gz.spawn("halo_" + nom, sdf_halo("halo_" + nom))
        if "jumeau" in self.fantomes:
            gz.spawn("jumeau", sdf_robot("jumeau", SARCELLE, 0.40))
        if "reel" in self.fantomes:
            # le robot reel : copie translucide un peu plus grosse (pas de scintillement quand il recouvre le robot Gazebo)
            gz.spawn("reel", sdf_robot("reel", BLEU, 0.35 if self.avec_sim else 0.0, gros=1.06 if self.avec_sim else 1.0))
        if self.avec_sim:
            x, y, ph = pose_sim if pose_sim is not None else (0.0, 0.0, 0.0)
            wx, wy = self.monde(x, y)
            gz.spawn("tb3_sim", sdf_tb3_sim("tb3_sim", "/sim", SARCELLE), pose=(wx, wy, 0.003, ph))
        for nom in self.halos:
            gz.pose("halo_" + nom, 0.0, 0.0, -1.0, 0.0)                # caches sous le sol jusqu'au depart
        for nom in self.fantomes:
            gz.pose(nom, 0.0, 0.0, -1.0, 0.0)

    # --- peinture
    def peindre(self, nom, t, x, y, e):
        v = self.voies.get(nom)
        if v is not None:
            v.peindre(t, x, y, e)

    def tour(self, nom):
        v = self.voies.get(nom)
        return v.trace.tour if v is not None else 0

    # --- robots : x, y, phi dans le repere canonique
    def pose_robot(self, nom, x, y, phi, pert):
        wx, wy = self.monde(x, y)
        if nom != "sim":                                              # le robot Gazebo n'est JAMAIS deplace : c'est la physique
            self.gz.pose(nom, wx, wy, 0.0, phi)
        h = "halo_" + nom
        if nom not in self.halos:
            return
        if pert:
            self.gz.pose(h, wx, wy, 0.0, 0.0)
        elif self.halo_actif.get(nom) is not False:
            self.gz.pose(h, 0.0, 0.0, -1.0, 0.0)
        self.halo_actif[nom] = bool(pert)

    def perturbation(self, t):
        p = self.pert
        return bool(p.get("actif")) and float(p["t0"]) <= t < float(p["t1"])


# ---------------------------------------------------------------------------------------------------------------
# Passerelle vers Gazebo (services de gazebo_ros)
# ---------------------------------------------------------------------------------------------------------------
class Gz:
    """File d'appels aux services /spawn_entity, /delete_entity, /set_entity_state (asynchrones, bornes).
    Ecoute aussi /model_states (modeles presents : nettoyage des restes d'un essai precedent) et /clock (facteur temps reel)."""

    MAX_VOL = 12

    def __init__(self, node):
        from gazebo_msgs.srv import SpawnEntity, DeleteEntity, SetEntityState
        from gazebo_msgs.msg import EntityState
        self.T = dict(spawn=SpawnEntity, del_=DeleteEntity, etat=SetEntityState)
        self.EntityState = EntityState
        self.node, self.cli = node, {}
        self.q, self.poses = deque(), {}
        self.exist, self.vol, self.nerr = set(), {}, 0
        self.modeles, self.rtf, self._clk = None, None, None
        self._id, self._t_msg, self._t_q, self._t_pret, self._ok = 0, 0.0, -1.0, None, False
        try:
            from gazebo_msgs.msg import ModelStates
            from rclpy.qos import qos_profile_sensor_data
            node.create_subscription(ModelStates, "/model_states", self._ms, qos_profile_sensor_data)
            from rosgraph_msgs.msg import Clock
            node.create_subscription(Clock, "/clock", self._clock, qos_profile_sensor_data)
        except ImportError:
            pass
        node.create_timer(0.01, self.pompe)

    def _ms(self, m):
        self.modeles = set(m.name)

    def _clock(self, m):
        t, w = m.clock.sec + 1e-9 * m.clock.nanosec, time.monotonic()
        if self._clk is None or t < self._clk[1]:
            self._clk = (w, t)
        elif w - self._clk[0] >= 2.0:
            self.rtf = (t - self._clk[1]) / (w - self._clk[0])
            self._clk = (w, t)

    def restes(self, prefixe):
        return [n for n in (self.modeles or ()) if n.startswith(prefixe)]

    # --- decouverte des services par suffixe de nom (le prefixe depend de l'espace de noms du plugin)
    NOMS = (("spawn", "/spawn_entity", "spawn_entity"), ("del_", "/delete_entity", "delete_entity"),
            ("etat", "/set_entity_state", "set_entity_state"))

    def prets(self):
        """Vrai quand les 3 services existent ET sont joignables dans les deux sens (service_is_ready).
        Envoyer une requete avant que la decouverte DDS soit finie perd la REPONSE (le serveur Gazebo affiche alors
        'failed to send response ... timeout') : on attend donc, puis 0,5 s de plus (et la liste des modeles, pour nettoyer)."""
        if self._ok:
            return True
        now = time.monotonic()
        if now - self._t_q < 0.5:
            return False
        self._t_q = now
        if len(self.cli) < 3:
            noms = dict((n, t) for n, t in self.node.get_service_names_and_types())
            for cle, suffixe, _ in self.NOMS:
                if cle in self.cli:
                    continue
                for n in noms:
                    if n.endswith(suffixe):
                        self.cli[cle] = self.node.create_client(self.T[cle], n)
                        break
        manque = [lib for cle, _, lib in self.NOMS if cle not in self.cli]
        raison = "introuvable(s)"
        if not manque:
            manque = [lib for cle, _, lib in self.NOMS if not self.cli[cle].service_is_ready()]
            raison = "pas encore joignable(s)"
        if manque:
            if now - self._t_msg > 3.0:
                self._t_msg = now
                print(f"En attente de Gazebo : service(s) {', '.join(manque)} {raison} "
                      "(lancer : bash lancer_gazebo.sh, meme domaine ROS)", flush=True)
            self._t_pret = None
            return False
        if self._t_pret is None:                                      # tout est joignable : 0,5 s de marge, puis on envoie
            self._t_pret = now
            return False
        if self.modeles is None and now - self._t_pret < 3.0:        # /model_states (1 Hz) : liste des restes a nettoyer
            return False
        self._ok = True
        print("Gazebo trouve : services spawn_entity, delete_entity, set_entity_state", flush=True)
        return True

    # --- API
    def spawn(self, nom, xml, pose=None):
        self.q.append(("spawn", nom, (xml, pose)))

    def delete(self, nom):
        self.q.append(("del_", nom, None))

    def barriere(self):
        self.q.append(("bar", None, None))

    def pose(self, nom, x, y, z, yaw):
        self.poses[nom] = (x, y, z, yaw)

    def occupe(self):
        return bool(self.q) or bool(self.vol)

    # --- pompe (minuteur 100 Hz)
    def pompe(self):
        if not self.prets():
            return
        now = time.monotonic()
        for i in [i for i, v in self.vol.items() if now - v[0] > 5.0]:     # reponse perdue : on libere et on le dit
            _, kind, nom = self.vol.pop(i)
            self._echec(kind, nom, "(pas de reponse du service apres 5 s)")
            if kind == "spawn":
                self.exist.add(nom)                                      # le modele existe sans doute : on peut le deplacer
        n = 0
        while self.q and len(self.vol) < self.MAX_VOL and n < 4:
            kind, nom, xml = self.q[0]
            if kind == "bar":
                if self.vol:
                    break
                self.q.popleft()
                continue
            self.q.popleft()
            self._envoyer(kind, nom, xml)
            n += 1
        if len(self.vol) < self.MAX_VOL + 4:
            for nom in list(self.poses):
                if nom in self.exist:
                    self._pose(nom, self.poses.pop(nom))

    def _suivi(self, fut, kind, nom):
        self._id += 1
        i = self._id
        self.vol[i] = (time.monotonic(), kind, nom)
        fut.add_done_callback(lambda f: self._fini(i, f, kind, nom))

    def _envoyer(self, kind, nom, payload):
        T = self.T[kind]
        req = T.Request()
        if kind == "spawn":
            xml, pose = payload
            req.name, req.xml, req.robot_namespace, req.reference_frame = nom, xml, "", "world"
            if pose is not None:
                req.initial_pose.position.x, req.initial_pose.position.y, req.initial_pose.position.z = \
                    float(pose[0]), float(pose[1]), float(pose[2])
                req.initial_pose.orientation.z, req.initial_pose.orientation.w = \
                    math.sin(float(pose[3]) / 2.0), math.cos(float(pose[3]) / 2.0)
        else:
            req.name = nom
        self._suivi(self.cli[kind].call_async(req), kind, nom)

    def _pose(self, nom, p):
        req = self.T["etat"].Request()
        s = self.EntityState()
        s.name, s.reference_frame = nom, "world"
        s.pose.position.x, s.pose.position.y, s.pose.position.z = float(p[0]), float(p[1]), float(p[2])
        s.pose.orientation.z, s.pose.orientation.w = math.sin(float(p[3]) / 2.0), math.cos(float(p[3]) / 2.0)
        req.state = s
        self._suivi(self.cli["etat"].call_async(req), "etat", nom)

    def _fini(self, i, fut, kind, nom):
        self.vol.pop(i, None)
        try:
            res = fut.result()
        except Exception as ex:                                        # noqa: BLE001
            self._echec(kind, nom, str(ex))
            return
        ok = bool(getattr(res, "success", True))
        if kind == "spawn":
            if ok:
                self.exist.add(nom)
            else:
                self._echec(kind, nom, getattr(res, "status_message", ""))
        elif kind == "del_":
            self.exist.discard(nom)
        elif not ok:
            self._echec(kind, nom, "")

    def _echec(self, kind, nom, msg):
        self.nerr += 1
        if self.nerr <= 8:
            print(f"Gazebo : echec {kind} '{nom}' {msg}", flush=True)


class Enregistreur:
    """Faux Gz pour les tests / --ecrire-sdf : garde les appels, ecrit les SDF."""

    def __init__(self, dossier=None):
        self.dossier, self.ops, self.exist, self.derniere_pose = dossier, [], set(), {}
        self.spawn_pose, self.rtf, self.modeles = {}, None, None
        if dossier:
            os.makedirs(dossier, exist_ok=True)

    def spawn(self, nom, xml, pose=None):
        self.ops.append(("spawn", nom))
        self.exist.add(nom)
        if pose is not None:
            self.spawn_pose[nom] = pose
        if self.dossier:
            open(os.path.join(self.dossier, nom + ".sdf"), "w").write(xml)

    def delete(self, nom):
        self.ops.append(("del", nom))
        self.exist.discard(nom)

    def barriere(self):
        self.ops.append(("bar", None))

    def pose(self, nom, x, y, z, yaw):
        self.ops.append(("pose", nom))
        self.derniere_pose[nom] = (x, y, z, yaw)

    def restes(self, prefixe):
        return []

    def occupe(self):
        return False


# ---------------------------------------------------------------------------------------------------------------
# Moteur : donnees (reel / sim / jumeau) -> scene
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


class Moteur:
    """Une source = un robot : "reel" (vrai TurtleBot, /tracking/state), "sim" (TurtleBot de Gazebo, /sim/tracking/state)
    ou "jumeau" (modele identifie, jumeau.py). Chaque source a son repere odom ; les series sont gardees en repere canonique."""

    def __init__(self, gz, a):
        self.gz, self.a = gz, a
        self.scene = self.cfg = None
        self.ser, self.starts, self.t_src, self.ptr = {}, {}, {}, {}
        self.approche, self.t_dernier = {}, {}
        self.titre = None
        self._hud = 0.0

    def config(self, cfg, reel=None, jum=None, titre=None, sim=None):
        """sim : None, ou (pose canonique de depart du robot Gazebo, depart de la trajectoire dans SON repere odom)."""
        a = self.a
        self.cfg = cfg
        depart = tuple(cfg.get("start") or (0.0, 0.0, 0.0))
        avec_sim = sim is not None
        avec_reel = bool(a.reel or a.rejouer)
        avec_jum = bool(a.jumeau or a.previsu or a.jumeau_csv)
        self.ser = {}
        if reel is not None or a.reel:
            self.ser["reel"] = reel if reel is not None else Serie()
        if avec_sim:
            self.ser["sim"] = Serie()
        if jum is not None or avec_jum:
            self.ser["jumeau"] = jum
        self.ser = {k: v for k, v in self.ser.items() if v is not None}
        self.starts = {"reel": depart, "jumeau": depart, "sim": sim[1] if avec_sim else None}
        self.t_src, self.ptr, self.approche, self.t_dernier = {}, {}, {}, {}
        if avec_sim:
            peintes = ("reel", "sim") if avec_reel else ("sim",)
        else:
            peintes = ("reel",) if avec_reel else ("jumeau",)
        fantomes = [n for n in ("reel", "jumeau") if (n == "reel" and avec_reel) or (n == "jumeau" and avec_jum)]
        self.scene = Scene(self.gz, cfg, a.echelle, a.mesure, a.largeur, sources_peintes=peintes, fantomes=fantomes,
                           avec_sim=avec_sim)
        self.scene.init(pose_sim=sim[0] if avec_sim else None)
        if a.reel and cfg.get("pose0") is not None:                   # le robot reel apparait des le depart, a sa pose initiale
            x, y, ph = canon(depart, *cfg["pose0"])
            self.scene.pose_robot("reel", x, y, ph, False)
        pr = cfg.get("params") or {}
        il = str(pr.get("inner_loop", "none")).replace("none", "sans")
        self.titre = titre or titre_essai(LABEL_CFG.get(il, il), cfg.get("pert") or {}, float(cfg["duree"]))
        print("Scene Gazebo construite : " + self.titre, flush=True)

    def jumeau_pret(self, serie):
        self.ser["jumeau"] = serie
        self.t_src["jumeau"] = self.t_src.get("reel", 0.0)
        print("Jumeau numerique pret.", flush=True)

    def maj_depart(self, nom, depart):
        self.starts[nom] = tuple(depart)

    def etat(self, nom, d):
        """Message /tracking/state (reel) ou /sim/tracking/state (sim)."""
        if self.scene is None or self.starts.get(nom) is None or nom not in self.ser:
            return
        x, y, ph = canon(self.starts[nom], d["x"], d["y"], d["phi"])
        self.t_dernier[nom] = time.monotonic()
        if d.get("st") == "TRACK" and d.get("ts", -1) >= 0 and d.get("xe") is not None:
            xr, yr, _ = canon(self.starts[nom], d["xr"], d["yr"])
            self.ser[nom].add(d["ts"], x, y, ph, xr, yr, 1000.0 * math.hypot(d["xe"], d["ye"]))
            self.t_src[nom] = d["ts"]
            if nom == "reel" and "jumeau" in self.ser:                # le jumeau est rejoue au rythme du robot reel
                self.t_src["jumeau"] = d["ts"]
        else:
            self.approche[nom] = (x, y, ph)
        self.rafraichir(nom)

    def rafraichir(self, nom=None, t=None):
        sc = self.scene
        if sc is None:
            return
        noms = [nom] if nom else list(self.ser)
        if nom == "reel" and "jumeau" in self.ser:
            noms.append("jumeau")
        for n in noms:
            if t is not None:
                self.t_src[n] = t
            ser, tn = self.ser.get(n), self.t_src.get(n, 0.0)
            k = bisect_right(ser.t, tn) if ser is not None else 0
            if ser is not None and n in sc.voies:                     # peint les nouveaux echantillons, et seulement eux
                for i in range(self.ptr.get(n, 0), k):
                    sc.peindre(n, ser.t[i], ser.x[i], ser.y[i], ser.e[i])
                self.ptr[n] = max(self.ptr.get(n, 0), k)
            pert = sc.perturbation(tn) if k > 0 else False
            if n == "jumeau":
                if ser is not None and ser.t and (self.ser.get("reel") is None or self.ser["reel"].t):
                    sc.pose_robot("jumeau", *interp(ser, tn), pert)
            elif k > 0:
                sc.pose_robot(n, ser.x[k - 1], ser.y[k - 1], ser.phi[k - 1], pert)
            elif n in self.approche:
                sc.pose_robot(n, *self.approche[n], False)
        self.hud(sc)

    def hud(self, sc):
        now = time.monotonic()
        if now - self._hud < 1.0:
            return
        self._hud = now
        morceaux, pert = [], False
        for n, lib in (("reel", "reel"), ("sim", "Gazebo"), ("jumeau", "jumeau")):
            s = self.ser.get(n)
            if s is None or not s.t:
                continue
            tn = self.t_src.get(n, 0.0)
            i = max(0, bisect_right(s.t, tn) - 1)
            morceaux.append((n, lib, tn, s.e[i]))
            pert = pert or sc.perturbation(tn)
        if not morceaux:
            return
        n0, _, t0, _ = morceaux[0]
        txt = f"t = {t0:5.1f} s | tour {sc.tour(n0) + 1} | " + " | ".join(f"erreur {lib} {e:5.1f} mm" for _, lib, _, e in morceaux)
        rtf = getattr(self.gz, "rtf", None)
        if rtf is not None and "sim" in self.ser:
            txt += f" | Gazebo x{rtf:.2f} temps reel" + ("  (TROP LENT : le robot Gazebo est ralenti)" if rtf < 0.85 else "")
        if pert:
            txt += " | PERTURBATION ACTIVE : " + texte_pert(sc.pert)
        print(txt, flush=True)


# ---------------------------------------------------------------------------------------------------------------
# Robot Gazebo : le MEME tracking_node.py, en sous-processus, branche sur /sim/odom et /sim/cmd_vel
# ---------------------------------------------------------------------------------------------------------------
def params_sim(cfg):
    """Parametres du noeud simule = ceux du noeud reel (cfg["params"]) + l'ancrage dans le repere odom DU ROBOT GAZEBO.
    Le robot Gazebo demarre a la meme pose, par rapport au depart de la trajectoire, que le robot reel (approche comprise) :
    son odom vaut (0, 0, 0) a cet endroit, le depart de la trajectoire y est donc la pose relative rel.
    -> (params, rel)"""
    p = {k: v for k, v in dict(cfg.get("params") or {}).items() if k not in ("viz", "log_path")}
    pose0 = tuple(cfg.get("pose0") or cfg["start"])
    rel = canon(pose0, *cfg["start"])                                # depart de la trajectoire vu depuis la pose initiale
    p.update(anchor="odom", x0=rel[0], y0=rel[1], phi0_deg=math.degrees(rel[2]), wait_go=True, viz=True,
             cmd_type="twist", use_sim_time=False)
    return p, rel


def fmt_param(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float):
        return repr(v)
    return str(v)


REMAP_SIM = ("-r", "__node:=tracking_node_sim", "-r", "/odom:=/sim/odom", "-r", "/cmd_vel:=/sim/cmd_vel",
             "-r", "/tracking/config:=/sim/tracking/config", "-r", "/tracking/state:=/sim/tracking/state")


def commande_sim(cfg, log_path):
    """Ligne de commande du noeud simule. /tracking/go n'est PAS remappe : c'est le signal de depart commun."""
    p, rel = params_sim(cfg)
    p["log_path"] = log_path
    cmd = [sys.executable, "-u", os.path.join(HERE, "tracking_node.py"), "--ros-args", *REMAP_SIM]
    for k, v in p.items():
        cmd += ["-p", f"{k}:={fmt_param(v)}"]
    return cmd, rel


class NoeudSim:
    """Sous-processus tracking_node.py (nom tracking_node_sim, topics /sim/*). Garde ses dernieres lignes pour le diagnostic."""

    def __init__(self, cfg, log_path):
        self.cmd, self.rel = commande_sim(cfg, log_path)
        self.log_path, self.proc, self.lignes = log_path, None, deque(maxlen=40)

    def lancer(self):
        self.proc = subprocess.Popen(self.cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
                                     cwd=os.getcwd())
        threading.Thread(target=self._lire, daemon=True).start()

    def _lire(self):
        for ligne in self.proc.stdout:
            ligne = ligne.rstrip()
            self.lignes.append(ligne)
            if any(k in ligne for k in ("ERROR", "Traceback", "ARRET", "WARN")):
                print("  [noeud simule] " + ligne, flush=True)

    def vivant(self):
        return self.proc is not None and self.proc.poll() is None

    def code(self):
        return None if self.proc is None else self.proc.poll()

    def arreter(self):
        p = self.proc
        if p is None or p.poll() is not None:
            return
        try:
            p.send_signal(signal.SIGINT)                              # le noeud envoie des vitesses nulles avant de sortir
            p.wait(timeout=4.0)
        except Exception:                                             # noqa: BLE001
            try:
                p.kill()
            except Exception:                                         # noqa: BLE001
                pass


def securite_cmd_vel(node):
    """Verifie, avant le depart, que RIEN de simule n'est branche sur le vrai robot (/cmd_vel, /odom) et que le robot Gazebo
    est bien pilote par /sim/cmd_vel. -> liste de problemes (vide = tout est bon)."""
    def noms(infos):
        return [(i.node_namespace.rstrip("/") + "/" + i.node_name) for i in infos]

    def simule(n):
        return "tracking_node_sim" in n or "tb3_sim" in n or n.startswith("/sim/")
    pb = []
    for topic in ("/cmd_vel", "/odom"):
        for role, infos in (("publie sur", node.get_publishers_info_by_topic(topic)),
                            ("est abonne a", node.get_subscriptions_info_by_topic(topic))):
            for n in noms(infos):
                if simule(n):
                    pb.append(f"{n} {role} {topic} (topic du VRAI robot)")
    if not any("tracking_node_sim" in n for n in noms(node.get_publishers_info_by_topic("/sim/cmd_vel"))):
        pb.append("le noeud simule ne publie pas sur /sim/cmd_vel")
    if not noms(node.get_subscriptions_info_by_topic("/sim/cmd_vel")):
        pb.append("personne n'ecoute /sim/cmd_vel : le plugin diff_drive du robot Gazebo n'est pas charge")
    return pb


def attendre_entree(file):
    """Thread : chaque ligne tapee (touche Entree) arrive dans la file du programme."""
    def run():
        while True:
            try:
                ligne = sys.stdin.readline()
            except Exception:                                         # noqa: BLE001
                return
            if ligne == "":
                return
            file.put(("entree", ligne.strip()))
    threading.Thread(target=run, daemon=True).start()


# ---------------------------------------------------------------------------------------------------------------
# Donnees des modes fichiers / sans robot reel
# ---------------------------------------------------------------------------------------------------------------
NODE_DEFAUT = dict(traj="circle", anchor="odom", x0=0.3, y0=0.0, phi0_deg=90.0, radius=0.5, v_ref=0.15, a=0.7, W=0.2,
                   duration=60.0)


def cfg_depuis_params(params, pose0=None):
    """Configuration au format du noeud (/tracking/config) calculee ici, pour un essai sans robot reel (--sim seul)."""
    from tracking_core import Circle, Eight
    p = {**NODE_DEFAUT, **params}
    if str(p["anchor"]) == "robot":
        depart = (0.0, 0.0, 0.0)
    else:
        depart = (float(p["x0"]), float(p["y0"]), math.radians(float(p["phi0_deg"])))
    traj = Circle(*depart, float(p["radius"]), float(p["v_ref"])) if p["traj"] == "circle" else Eight(*depart, float(p["a"]), float(p["W"]))
    per = (2.0 * math.pi * traj.R / traj.v_ref) if isinstance(traj, Circle) else (2.0 * math.pi / traj.W)
    pts = [traj.ref(per * i / 360) for i in range(360)]
    return dict(params=p, pose0=list(pose0 or depart), start=list(traj.start), periode=per, duree=float(p["duration"]),
                path=[[round(q[0], 4), round(q[1], 4)] for q in pts], pert=pert_depuis_params(p))


def charger_fichiers(a, ros_params):
    """--rejouer / --previsu -> (cfg, serie reelle ou None, serie jumeau ou None)."""
    reel = jum = None
    params = None
    if a.rejouer:
        reel, pose0 = lire_csv(a.rejouer)
        nom = os.path.basename(a.rejouer)[:-4]
        try:
            if a.campagne:
                cas, cfg_ = a.campagne.split(":")
            else:
                cas, cfg_, _rep = nom.split("__")
            params = campagne_params(cas, cfg_)
        except (ValueError, SystemExit):
            params = None
    else:
        pose0 = tuple(float(v) for v in a.pose0.split(",")) if a.pose0 else (0.0, 0.0, 0.0)
        params = dict(ros_params)
        if a.campagne:
            params = {**campagne_params(*a.campagne.split(":")), **params}
    if a.jumeau_csv:
        jum, _ = lire_csv(a.jumeau_csv)
    elif a.jumeau or a.previsu:
        if not params:
            raise SystemExit("jumeau : parametres inconnus (nom de log hors format cas__config__bloc.csv) ; "
                             "utiliser --campagne cas:config ou --ros-args -p ...")
        fd, out = tempfile.mkstemp(suffix=".csv")
        os.close(fd)
        print("calcul du jumeau numerique ...", flush=True)
        lancer_jumeau(out, params=params, pose0=pose0)
        jum, _ = lire_csv(out)
    ref = reel or jum
    per, path = periode_et_chemin(ref)
    duree = max(s.t[-1] for s in (reel, jum) if s)
    cfg = dict(path=path.tolist(), periode=a.periode or per, duree=duree, pert=pert_depuis_params(params or {}),
               marques=parse_marques(a.marque, pose0), params=params or {}, pose0=list(pose0))
    return cfg, reel, jum


def parse():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--reel", action="store_true", help="temps reel : topics /tracking/* du noeud lance avec viz:=true")
    g.add_argument("--rejouer", metavar="LOG.csv", help="rejoue un log du robot")
    g.add_argument("--previsu", action="store_true", help="jumeau seul, avant l'essai (--campagne cas:config)")
    ap.add_argument("--sim", action="store_true",
                    help="robot TurtleBot3 simule par la physique de Gazebo, pilote par le meme tracking_node.py (avec --reel, "
                         "ou seul avec --campagne cas:config pour un essai sans robot reel)")
    ap.add_argument("--jumeau", action="store_true", help="ajoute le jumeau numerique (modele identifie, pas la physique de Gazebo)")
    ap.add_argument("--jumeau-csv", help="log d'un jumeau deja calcule (jumeau.py --out ...)")
    ap.add_argument("--campagne", help="cas:config, ex. gain_w:fntsm_dob")
    ap.add_argument("--pose0", help="x,y,phi du robot au depart (previsu, --sim seul)")
    ap.add_argument("--mesure", choices=["erreur", "ecart"], default="erreur")
    ap.add_argument("--echelle", type=float, default=30.0, help="erreur (mm) = rouge")
    ap.add_argument("--vitesse", type=float, default=1.0, help="vitesse de lecture (rejeu, previsu)")
    ap.add_argument("--boucle", action="store_true", help="recommence a la fin (rejeu, previsu)")
    ap.add_argument("--periode", type=float, help="periode de la trajectoire (s), si la detection echoue")
    ap.add_argument("--marque", action="append", metavar="nom:x,y", help="repere au sol (repere du robot au depart)")
    ap.add_argument("--largeur", type=float, default=0.03, help="largeur du ruban de la trajectoire (m)")
    ap.add_argument("--journal-sim", default="sim_gazebo.csv", help="log du noeud simule (defaut : sim_gazebo.csv, dossier courant)")
    ap.add_argument("--ecrire-sdf", metavar="DOSSIER", help="ecrit les SDF de la scene (sans Gazebo ni ROS) et quitte")
    ap.add_argument("--ecrire-monde", metavar="FICHIER", help="ecrit le fichier .world et quitte")
    ap.add_argument("--arene", type=float, default=1.6, help="cote de l'arene (m) pour --ecrire-monde")
    ap.add_argument("--vue", choices=["incline", "haut"], default="incline", help="camera initiale de Gazebo")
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
    if a.sim and (a.rejouer or a.previsu):
        raise SystemExit("--sim : a utiliser avec --reel, ou seul (avec --campagne cas:config) ; pas avec --rejouer / --previsu")
    if a.sim and a.jumeau:
        raise SystemExit("--sim et --jumeau : choisir l'un ou l'autre (le robot Gazebo remplace le jumeau)")
    return a, params


def typer_params(p):
    """Valeurs de --ros-args -p (texte) -> types Python (comme ROS : bool, entier, decimal, texte)."""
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


# ---------------------------------------------------------------------------------------------------------------
# Programme : modes fichiers (rejeu, previsu) et modes temps reel (--reel, --sim)
# ---------------------------------------------------------------------------------------------------------------
class AppliTempsReel:
    """Etats : attente_cfg -> construction -> (attente_odom) -> attente_sim -> pret -> suivi -> termine.
    Le noeud reel (wait_go:=true) publie sa configuration ; on construit alors la scene, on y pose le robot Gazebo, on lance
    son noeud de suivi, et la touche Entree envoie /tracking/go aux deux noeuds a la fois."""

    def __init__(self, a, node, gz, ros_params):
        import queue as _q
        from std_msgs.msg import String, Empty
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        self.a, self.node, self.gz = a, node, gz
        self.mot = Moteur(gz, a)
        self.file = _q.Queue()
        self.cfg_att, self.cfg, self.ident = None, None, 0
        self.ph, self.t_ph, self.sim, self.rel = "attente_cfg", time.monotonic(), None, None
        self.sim_cfg_ok, self.odom_sim, self.t_go, self.t_msg = False, None, None, 0.0
        self.t_fin_msg = False
        self.pub_cmd_sim = None
        self.pub_go = node.create_publisher(Empty, "/tracking/go", 10)
        if a.reel:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            node.create_subscription(String, "/tracking/config", lambda m: self.file.put(("cfg", json.loads(m.data))), qos)
            node.create_subscription(String, "/tracking/state", lambda m: self.file.put(("st", json.loads(m.data))), 10)
        if a.sim:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
            node.create_subscription(String, "/sim/tracking/config", lambda m: self.file.put(("scfg", json.loads(m.data))), qos)
            node.create_subscription(String, "/sim/tracking/state", lambda m: self.file.put(("sst", json.loads(m.data))), 10)
            from nav_msgs.msg import Odometry
            node.create_subscription(Odometry, "/sim/odom", lambda m: self.file.put(("odom", None)), 10)
        if not a.reel:                                                # --sim seul : la configuration vient des parametres
            params = typer_params(ros_params)
            if a.campagne:
                params = {**campagne_params(*a.campagne.split(":")), **params}
            if not params:
                raise SystemExit("--sim seul : donner les parametres (--campagne cas:config et/ou --ros-args -p ...)")
            pose0 = tuple(float(v) for v in a.pose0.split(",")) if a.pose0 else None
            d = cfg_depuis_params(params, pose0)
            d["marques"] = parse_marques(a.marque, d["start"])
            self.cfg_att = d
        else:
            print("En attente du noeud de suivi reel (le lancer avec -p viz:=true -p wait_go:=true) ...", flush=True)
        attendre_entree(self.file)

    # --- evenements
    def vider(self):
        import queue as _q
        for _ in range(400):
            try:
                kind, d = self.file.get_nowait()
            except _q.Empty:
                break
            if kind == "cfg":
                self.recoit_cfg(d)
            elif kind == "st":
                self.mot.etat("reel", d)
            elif kind == "sst":
                self.mot.etat("sim", d)
            elif kind == "scfg":
                self.recoit_cfg_sim(d)
            elif kind == "odom":
                if self.ph == "attente_odom":                          # seulement apres la mise en place du NOUVEAU robot Gazebo
                    self.odom_sim = time.monotonic()
            elif kind == "jum" and d[0] == self.ident:
                self.mot.jumeau_pret(d[1])
            elif kind == "entree":
                self.entree()

    def recoit_cfg(self, d):
        p = d.get("params") or {}
        if self.a.sim and not p.get("wait_go"):
            print("ATTENTION : le noeud reel n'a pas wait_go:=true -> depart simultane impossible. Arretez-le (Ctrl+C) et "
                  "relancez-le avec  -p viz:=true -p wait_go:=true", flush=True)
            return
        d["marques"] = parse_marques(self.a.marque, d["start"])
        self.cfg_att = d

    def recoit_cfg_sim(self, d):
        if self.ph not in ("attente_sim", "pret") or self.rel is None:
            return
        att = self.rel
        r = d.get("start") or att
        if max(abs(r[0] - att[0]), abs(r[1] - att[1]), abs(wrap(r[2] - att[2]))) > 0.02:
            print(f"ATTENTION : le noeud simule s'est ancre en ({r[0]:.3f}, {r[1]:.3f}, {math.degrees(r[2]):.0f} deg) au lieu de "
                  f"({att[0]:.3f}, {att[1]:.3f}, {math.degrees(att[2]):.0f} deg) : le robot Gazebo a bouge avant le depart ?", flush=True)
        self.mot.maj_depart("sim", r)
        self.sim_cfg_ok = True

    # --- phases
    def aller(self, ph):
        self.ph, self.t_ph = ph, time.monotonic()

    def nouvel_essai(self):
        a, d = self.a, self.cfg_att
        self.cfg_att = None
        if self.sim is not None:
            self.sim.arreter()
        self.ident += 1
        self.cfg, self.sim, self.rel = d, None, None
        self.sim_cfg_ok, self.odom_sim, self.t_go, self.t_fin_msg = False, None, None, False
        sim = None
        if a.sim:
            _, self.rel = params_sim(d)
            pose_sim = canon(tuple(d["start"]), *d["pose0"])
            sim = (pose_sim, self.rel)
        self.mot.config(d, sim=sim)
        if a.jumeau and not a.sim:
            threading.Thread(target=self._jumeau, args=(d, self.ident), daemon=True).start()
        self.aller("construction")

    def _jumeau(self, cfg, ident):
        try:
            fd, out = tempfile.mkstemp(suffix=".csv")
            os.close(fd)
            lancer_jumeau(out, params=cfg["params"], pose0=cfg["pose0"])
            s, _ = lire_csv(out)
            self.file.put(("jum", (ident, s)))
        except Exception as ex:                                        # noqa: BLE001
            print("jumeau indisponible :", str(ex)[-300:], flush=True)

    def diagnostic_sim(self, titre):
        print(f"\nPROBLEME : {titre}", flush=True)
        if self.sim is not None and self.sim.lignes:
            print("  dernieres lignes du noeud simule :", flush=True)
            for ligne in list(self.sim.lignes)[-10:]:
                print("    " + ligne, flush=True)

    def tic(self):
        a, mot = self.a, self.mot
        pret_gz = self.gz.prets()
        self.vider()
        now = time.monotonic()
        if self.cfg_att is not None and pret_gz:
            self.nouvel_essai()
        if self.ph == "attente_cfg" and a.reel and now - self.t_msg > 15.0:
            self.t_msg = now
            print("... toujours en attente du noeud reel (python3 tracking_node.py --ros-args ... -p viz:=true -p wait_go:=true)", flush=True)
        elif self.ph == "construction" and not self.gz.occupe():
            if a.sim:
                self.aller("attente_odom")
                print("Robot Gazebo pose dans la scene ; attente de /sim/odom ...", flush=True)
            else:
                self.pret()
        elif self.ph == "attente_odom":
            if self.odom_sim is not None:
                self.sim = NoeudSim(self.cfg, os.path.abspath(a.journal_sim))
                self.sim.lancer()
                print("Noeud de suivi du robot Gazebo lance (tracking_node_sim, topics /sim/*, journal : " + self.sim.log_path + ")", flush=True)
                self.aller("attente_sim")
            elif now - self.t_ph > 12.0:
                self.diagnostic_sim("le robot Gazebo ne publie pas /sim/odom")
                print("  - le plugin libgazebo_ros_diff_drive.so est-il charge ?  voir le terminal de Gazebo (Failed to load plugin ...)\n"
                      "  - ls /opt/ros/humble/lib/libgazebo_ros_diff_drive.so   (paquet ros-humble-gazebo-plugins)\n"
                      "  - ros2 topic list   (doit montrer /sim/odom et /sim/cmd_vel)", flush=True)
                self.aller("erreur")
        elif self.ph == "attente_sim":
            if self.sim_cfg_ok:
                self.pret()
            elif not self.sim.vivant():
                self.diagnostic_sim(f"le noeud simule s'est arrete (code {self.sim.code()})")
                self.aller("erreur")
            elif now - self.t_ph > 25.0:
                self.diagnostic_sim("le noeud simule n'a pas publie sa configuration en 25 s")
                self.aller("erreur")
        elif self.ph == "pret" and mot.t_dernier:                      # le noeud reel est parti sans signal (wait_go:=false)
            self.aller("suivi")
            self.t_go = now
        elif self.ph == "suivi":
            if a.sim and mot.t_dernier.get("sim") is None and now - self.t_go > 4.0:
                self.diagnostic_sim("aucun etat du robot Gazebo 4 s apres le depart")
                self.t_go = now + 3600.0
            vus = [t for t in mot.t_dernier.values()]
            if vus and now - max(vus) > 2.0 and not self.t_fin_msg:
                self.t_fin_msg = True
                print("essai termine ou interrompu (la scene reste affichee jusqu'au prochain essai).", flush=True)
                self.aller("termine")

    def pret(self):
        self.aller("pret")
        wait_go = bool((self.cfg.get("params") or {}).get("wait_go")) or self.a.sim
        rtf = getattr(self.gz, "rtf", None)
        print("\n" + "=" * 78, flush=True)
        if not wait_go:
            print(" Scene prete. Le noeud reel n'attend pas de signal de depart (wait_go:=false) : il part de lui-meme.", flush=True)
        else:
            print(" PRET : parcours dessine, robot Gazebo en place, noeuds de suivi en attente.", flush=True)
            if rtf is not None:
                print(f" Gazebo tourne a x{rtf:.2f} du temps reel" + ("  (< 0.85 : fermer les autres programmes)" if rtf < 0.85 else ""), flush=True)
            if self.a.reel:
                print(" Une main sur l'arret du robot reel (Ctrl+C dans le terminal du noeud).", flush=True)
                print(" >>> Appuyez sur Entree pour lancer les deux robots au meme instant. <<<", flush=True)
            else:
                print(" >>> Appuyez sur Entree pour lancer le robot Gazebo. <<<", flush=True)
        print("=" * 78 + "\n", flush=True)

    def entree(self):
        a = self.a
        if self.ph != "pret":
            print(f"(Entree ignoree : pas encore pret, etat = {self.ph})", flush=True)
            return
        if not (bool((self.cfg.get("params") or {}).get("wait_go")) or a.sim):
            print("(Entree sans effet : le noeud reel n'attend pas de signal, wait_go:=false)", flush=True)
            return
        attendus = (1 + (1 if a.reel else 0)) if a.sim else 1
        n = self.pub_go.get_subscription_count()
        if a.sim:
            pb = securite_cmd_vel(self.node)
            if pb:
                print("DEPART REFUSE (securite) :", flush=True)
                for p in pb:
                    print("  - " + p, flush=True)
                return
        if n < attendus:
            noms = [(i.node_namespace.rstrip("/") + "/" + i.node_name) for i in self.node.get_subscriptions_info_by_topic("/tracking/go")]
            print(f"DEPART REFUSE : {n} abonne(s) a /tracking/go, {attendus} attendu(s) ({'noeud reel + noeud simule' if a.reel else 'noeud simule'}). "
                  f"Abonnes vus : {noms or 'aucun'}. Verifier wait_go:=true puis rappuyer sur Entree.", flush=True)
            return
        from std_msgs.msg import Empty
        self.pub_go.publish(Empty())
        self.t_go = time.monotonic()
        self.aller("suivi")
        print("DEPART envoye (/tracking/go) : les deux robots partent maintenant.", flush=True)

    def arreter(self):
        """Fin du programme : arrete le noeud simule et le robot Gazebo (vitesse nulle sur /sim/cmd_vel uniquement)."""
        if self.sim is not None:
            self.sim.arreter()
        try:
            if self.a.sim:
                from geometry_msgs.msg import Twist
                pub = self.node.create_publisher(Twist, "/sim/cmd_vel", 10)
                for _ in range(3):
                    pub.publish(Twist())
                    time.sleep(0.05)
        except Exception:                                              # noqa: BLE001
            pass


def mode_fichiers(a, ros_params, node, gz):
    mot = Moteur(gz, a)
    cfg, reel, jum = charger_fichiers(a, ros_params)
    etat = dict(pret=False, attente=False, t=0.0, dernier=time.monotonic(), fin=False)

    def tic():
        if not etat["pret"]:
            if not gz.prets():
                return
            mot.config(cfg, reel, jum)
            etat["pret"], etat["attente"] = True, True
            return
        if etat["attente"]:                                            # la scene se construit : on attend la fin des appels
            if gz.occupe():
                return
            etat.update(attente=False, t=0.0, dernier=time.monotonic(), fin=False)
            return
        now = time.monotonic()
        dt, etat["dernier"] = now - etat["dernier"], now
        if etat["fin"]:
            return
        etat["t"] += dt * a.vitesse
        duree = float(cfg["duree"])
        mot.rafraichir(t=min(etat["t"], duree))
        if etat["t"] > duree + 3.0:
            if a.boucle:
                mot.config(cfg, reel, jum)
                etat["attente"] = True
            elif not etat["fin"]:
                etat["fin"] = True
                print("fin du rejeu (Ctrl+C pour quitter).", flush=True)
    node.create_timer(0.05, tic)


def main():
    a, ros_params = parse()
    if a.ecrire_monde:
        open(a.ecrire_monde, "w").write(monde_sdf(a.arene, a.vue))
        print("monde ecrit :", a.ecrire_monde, "(verifier : gz sdf -k", a.ecrire_monde + ")")
        return
    if a.ecrire_sdf:
        if not (a.rejouer or a.previsu or a.sim):
            raise SystemExit("--ecrire-sdf : utiliser avec --previsu --campagne cas:config (ou --rejouer LOG, ou --sim --campagne cas:config)")
        enr = Enregistreur(a.ecrire_sdf)
        if a.sim:
            params = typer_params(ros_params)
            if a.campagne:
                params = {**campagne_params(*a.campagne.split(":")), **params}
            cfg = cfg_depuis_params(params)
            cfg["marques"] = parse_marques(a.marque, cfg["start"])
            p, rel = params_sim(cfg)
            Moteur(enr, a).config(cfg, sim=(canon(tuple(cfg["start"]), *cfg["pose0"]), rel))
            cmd, _ = commande_sim(cfg, "sim_gazebo.csv")
            print("noeud simule :", " ".join(cmd[2:]))
        else:
            cfg, reel, jum = charger_fichiers(a, ros_params)
            Moteur(enr, a).config(cfg, reel, jum)
        sc_names = sorted(n for n in enr.exist)
        print(f"{len(sc_names)} fichiers SDF ecrits dans {a.ecrire_sdf} :", ", ".join(sc_names))
        print(f"verifier avec Gazebo :  for f in {a.ecrire_sdf}/*.sdf; do gz sdf -k $f; done")
        return
    if not (a.reel or a.rejouer or a.previsu or a.sim):
        raise SystemExit("choisir un mode : --reel [--sim], --sim --campagne cas:config, --rejouer LOG.csv ou --previsu")
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)         # Ctrl+C = KeyboardInterrupt : on arrete proprement
    node = rclpy.create_node("gazebo_viz")
    gz = Gz(node)
    appli = None
    if a.reel or a.sim:
        appli = AppliTempsReel(a, node, gz, ros_params)
        node.create_timer(0.02, appli.tic)
    else:
        mode_fichiers(a, ros_params, node, gz)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if appli is not None:
            appli.arreter()
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:                                              # noqa: BLE001
            pass


if __name__ == "__main__":
    main()

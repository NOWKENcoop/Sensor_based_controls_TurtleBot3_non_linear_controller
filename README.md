# Suivi de trajectoire robuste d'un TurtleBot3 Burger
### Boucle externe de Kanayama + boucle interne FNTSM adaptée (article de Xie et al., 2021), avec observateur de perturbation en extension

> **Document vivant** : chaque étape a un statut (✅ fait · 🔧 en cours · ⬜ à faire). On met à jour les
> statuts, les chiffres et les figures au fur et à mesure (voir le [journal](#13-journal-davancement)).
> Les figures se régénèrent avec `python3 tb3_fntsm/scripts/make_figures.py`.

---

## Sommaire
1. [Objectif et contexte](#1-objectif-et-contexte)
2. [Matériel et environnement](#2-matériel-et-environnement)
3. [Contenu du dépôt](#3-contenu-du-dépôt)
4. [Architecture de commande](#4-architecture-de-commande)
5. [Trajectoires choisies](#5-trajectoires-choisies)
6. [Guide d'exécution, étape par étape](#6-guide-dexécution-étape-par-étape)
7. [Résultats obtenus](#7-résultats-obtenus)
8. [Adaptation de l'article](#8-adaptation-de-larticle-et-comparaison)
9. [Paramètres du nœud `tracking_node`](#9-paramètres-du-nœud-tracking_node)
10. [Format des fichiers de log](#10-format-des-fichiers-de-log)
11. [Pièges rencontrés et dépannage](#11-pièges-rencontrés-et-dépannage)
12. [Sécurité](#12-sécurité)
13. [Journal d'avancement](#13-journal-davancement)
14. [Références](#14-références)

---

## 1. Objectif et contexte

Projet de groupe (5A robotique) : **appliquer et commenter**, sur un vrai **TurtleBot3 Burger** (ROS 2 Humble),
la commande robuste de suivi de trajectoire de l'article imposé :

> H. Xie, J. Zheng, R. Chai, H. T. Nguyen, 2021, « Robust tracking control of a differential drive wheeled mobile
> robot using fast nonsingular terminal sliding mode », *Computers & Electrical Engineering*, 96, 107488.
> (titre et auteurs relevés sur la fiche de la bibliothèque de UTS ; numéro d'article repris du sujet.)

La commande a deux niveaux :

| Boucle | Rôle | Ce que l'on a fait |
|---|---|---|
| **Externe** (cinématique) | corrige l'erreur de position à partir de la pose `/odom` | loi de **Kanayama** (équations 49 et 53 de l'article) |
| **Interne** (dynamique) | fait suivre au robot les vitesses demandées, malgré les perturbations | **FNTSM adaptée** au robot réel (§8) |

Démarche : simulation → Gazebo → **robot réel**. Le travail se concentre sur le robot réel, avec un
simulateur validé sur les mesures pour prévoir les essais et les comparer aux résultats.

**Résultat principal à ce jour** : avec un actionneur angulaire dégradé de 20 %, la boucle interne divise
l'erreur de suivi par 2 sur le robot réel (23,1 → 11,4 mm), et deux filtres réduisent de 78 % l'agitation de la
commande qu'elle provoquait, sans perdre ce gain. Sur six situations, l'erreur moyenne baisse de 26 à 68 %. Voir le [§7](#7-résultats-obtenus).

**Prochaine étape scientifique** : les résultats actuels sont des essais uniques. On ajoute (i) un **observateur de
perturbation** (extension hors article, validée en simulation), (ii) une **campagne d'essais répétés** avec
statistiques et ablation (étape 9), (iii) des **perturbations physiques** mesurées au sol (étape 10).

---

## 2. Matériel et environnement

| Élément | Valeur |
|---|---|
| Robot | TurtleBot3 **Burger** (empattement des roues L = 0,160 m), Raspberry Pi à bord |
| ROS | ROS 2 **Humble**, paquet `turtlebot3_node` 2.3.3 |
| Commande | `/cmd_vel` de type `geometry_msgs/Twist` |
| Odométrie | `/odom`, environ 20 Hz (pose + vitesse) |
| PC | CO-ROBOT09 (utilisateur `polytech`) ; **notre dossier : `~/projet_fntsm`** |
| `ROS_DOMAIN_ID` | **47** (le domaine 30 est partagé avec d'autres robots : il perturbe les essais) |

> ⚠️ Sur ce PC, le `.bashrc` force le domaine 30 et source `~/turtlebot3_ws`. **Ne rien modifier** : dans chaque
> terminal, faire `source ~/projet_fntsm/env.sh`, qui fixe le domaine 47.

---

## 3. Contenu du dépôt

Dépôt : `~/projet_fntsm/src` (racine git). Scripts : `tb3_fntsm/scripts/`.

```
src/
├── README.md                     ← ce document
├── docs/figures/                 ← figures (générées par make_figures.py)
└── tb3_fntsm/scripts/
    ├── tracking_core.py          ← cœur sans ROS : trajectoires, Kanayama, saturation, CmdQuantizer, Perturbation
    ├── tracking_node.py          ← nœud ROS 2 (lit /odom, publie /cmd_vel, écrit le log)
    ├── inner_loop.py             ← boucle interne : FNTSM adaptée (AxisFNTSM), observateur (AxisDOB), InnerLoop, MovingAverage3
    ├── robot_model_sim.py        ← simulateur du robot réel identifié (validé sur 5 essais)
    ├── inner_loop_robot_sim.py   ← simulation sans / avec boucle interne et perturbations
    ├── inner_loop_sim.py         ← reproduction de la boucle interne de l'article (robot de l'article)
    ├── kanayama_sim.py           ← simulation de la boucle externe seule
    ├── essai_echelon.py          ← essais d'échelon sur le robot (identification)
    ├── analyse_echelon.py        ← analyse des échelons (gains, retards)
    ├── compare_fntsm.py          ← compare des logs réels avec / sans boucle interne (essais isolés)
    ├── run_campagne.sh           ← campagne d'essais répétés sur le robot (ordre aléatoire, reprise)
    ├── analyse_campagne.py       ← statistiques de la campagne : IC95, comparaisons par paires, sensibilité à l'âge de la pose
    ├── odom_sol.py               ← valeurs attendues pour la validation de l'odométrie au sol
    ├── analyse_log.py            ← résumé d'un log de suivi (erreur moyenne, max, finale)
    ├── plot_log.py               ← tracé d'un log
    ├── diag_reponse.py           ← diagnostic de la réponse du robot
    ├── engage_sim.py             ← simulation de l'engagement, hors ROS
    ├── make_figures.py           ← régénère les figures de ce README
    └── (smoke_test_node.py, make_ref_sdf.py, check_temps_fini.py : à décrire par l'équipe)
```
*(Les descriptions de `kanayama_sim.py`, `plot_log.py`, `diag_reponse.py` et `engage_sim.py` sont déduites de leurs noms : à corriger au besoin.)*

**Principe de conception** : tout ce qui décide de la commande est en Python pur dans `tracking_core.py`
et `inner_loop.py`. Le nœud ROS et les simulateurs appellent les **mêmes classes** : ce qui est testé en
simulation est exactement ce qui tourne sur le robot.

---

## 4. Architecture de commande

![Chaîne de commande](docs/figures/fig_architecture.png)

À chaque pas (20 Hz) :

1. `Tracker.step` : calcule les vitesses voulues `(vd, wd)` par la loi de Kanayama à partir de l'erreur de pose ;
2. `InnerLoop.step` (optionnel, `inner_loop:=fntsm`, `dob` ou `fntsm_dob`) : corrige `(vd, wd)` d'après la vitesse **mesurée** (terme glissant de l'article adapté et/ou observateur de perturbation) ;
3. `Perturbation` (essais de robustesse seulement) : biais ou perte de gain injectés sur la commande ;
4. saturation au niveau des **roues** : `|v| + |w|·L/2 ≤ 0,20 m/s`, en gardant la courbure `w/v` ;
5. `CmdQuantizer` : compense la **troncature au centième** du robot (§11) ;
6. publication sur `/cmd_vel`.

Valeurs de la loi de Kanayama retenues : `kx = 1,7`, `ky = 30`, `kφ = 6`.

---

## 5. Trajectoires choisies

![Trajectoires de référence](docs/figures/fig_trajectoires.png)

| Trajectoire | Paramètres | Durée | Emprise | Rôle |
|---|---|---|---|---|
| **Cercle R = 0,30 m** | `v_ref = 0,12 m/s` | 15,7 s par tour (essai : 40 s ; 3 tours : 47,1 s) | 0,60 × 0,60 m | **essai principal** : base de comparaison sans / avec boucle interne |
| **Cercle R = 0,20 m** | `v_ref = 0,10 m/s` | 12,6 s par tour | 0,40 × 0,40 m | courbure plus forte |
| **Huit (Gerono)** | `a = 0,4 m`, `W = 0,2 rad/s` | 31,4 s par huit (35 s en essai) | 0,73 × 0,73 m (huit tourné de −45°) | courbure variable, changement de sens de rotation |

**Espace libre à prévoir** : au moins 1 m × 1 m autour du robot pour les cercles, 1,2 m × 1,2 m pour le huit.
La trajectoire est **ancrée sur la pose du robot** au lancement (`anchor:=robot`) : on pose le robot, on lance.

### Pourquoi ces vitesses : la règle du plafond de roue

![Plafond de roue](docs/figures/fig_plafond_roue.png)

Le robot ne dépasse pas environ **0,197 m/s sur une roue**. En courbe, la roue extérieure doit aller à
`v_ref + |w_ref|·L/2`. Il faut garder une **réserve** pour que la correction puisse agir : on vise
**≤ 0,16 m/s** sur la roue extérieure. C'est pourquoi le cercle R = 0,3 m se fait à 0,12 m/s et non à
0,15 m/s : à 0,15 m/s la réserve est inférieure à 0,01 m/s et l'erreur monte à 66 mm, sans que le
régulateur y puisse quelque chose.

### Phase d'approche (mode `hybrid`, par défaut)

![Mode hybride](docs/figures/fig_approche_hybride.png)

Si le robot n'est pas sur le point de départ, il y va d'abord : ① il s'aligne sur place, ② il avance,
③ il se met dans l'axe de la trajectoire, ④ le suivi (Kanayama, éventuellement avec la boucle interne)
démarre, avec une horloge de référence qui part de zéro à cet instant. Avec `anchor:=robot`, les phases ①–③
sont immédiates.

---

## 6. Guide d'exécution, étape par étape

**Avant tout** : lire la [sécurité (§12)](#12-sécurité). Chaque étape indique son *but*, ses *commandes*, le
*résultat attendu* et le *critère de réussite*.

| # | Étape | Statut |
|---|---|---|
| 0 | Préparer la machine et lancer le robot | ✅ |
| 1 | Vérifier la communication | ✅ |
| 2 | Identifier le robot (échelons) | ✅ |
| 3 | Suivi sans boucle interne (cercle, huit) | ✅ |
| 4 | Valider l'odométrie au sol | ✅ |
| 5 | Boucle interne FNTSM : nominal, biais, gain dégradé | ✅ |
| 6 | Réduire l'agitation de la commande | ✅ |
| 7 | Autres perturbations (choc, gain linéaire) et huit avec boucle interne | ✅ |
| 8 | Observateur de perturbation (extension du projet) : conception et simulation | ✅ |
| 9 | **Campagne d'essais répétés** sur le robot (statistiques, ablation) | ⬜ |
| 10 | **Perturbations physiques** et mesure au sol | ⬜ |
| 11 | Simulations de référence | ✅ |
| 12 | Sauvegarde git | à chaque étape |
| 13 | Rédaction du rapport | ⬜ |

### Étape 0 : préparer la machine et lancer le robot  ✅

**But** : un terminal propre, dans le bon domaine ROS, avec le robot lancé.

Sur le PC (dans **chaque** terminal) :
```bash
source ~/projet_fntsm/env.sh        # doit afficher : ROS_DOMAIN_ID = 47
cd ~/projet_fntsm/src/tb3_fntsm/scripts
```
Sur le robot (Raspberry Pi, en `ssh ubuntu@<adresse du robot>` ; adresse à confirmer, 192.168.0.200 sur l'ancien) :
```bash
export TURTLEBOT3_MODEL=burger
export ROS_DOMAIN_ID=47
ros2 launch turtlebot3_bringup robot.launch.py
```
**Critère** : le bringup démarre sans erreur et ne s'arrête pas.

### Étape 1 : vérifier la communication  ✅

```bash
ros2 topic list                    # /odom, /cmd_vel, ... doivent apparaître
ros2 topic hz /odom                # attendu : environ 20 Hz
ros2 topic info /cmd_vel           # attendu : Publisher count: 0 (personne d'autre ne commande le robot)
```
**Critère** : `/odom` à ≈ 20 Hz et **aucun autre publieur** sur `/cmd_vel`. Un publieur étranger = mauvais
domaine (§11).

### Étape 2 : identifier le robot (échelons)  ✅

**But** : mesurer le gain et le retard du robot, base du simulateur et de la boucle interne.
Place libre : 1 m devant le robot (ligne droite) puis rotation sur place.
```bash
python3 essai_echelon.py --ros-args -p use_sim_time:=false -p log_path:=echelon_01.csv
python3 analyse_echelon.py echelon_01.csv
```
Refaire 5 fois. Échelon en courbe (0,8 m libre à gauche et devant) :
```bash
python3 essai_echelon.py --ros-args -p use_sim_time:=false -p seq:=combo -p log_path:=combo_01.csv
```
**Résultats attendus** (moyenne de 5 essais) : gain linéaire **0,997**, gain angulaire **0,947**, retard
équivalent (td + τ) ≈ **165 ms** en linéaire et **130 ms** en angulaire. Distance d'arrêt ≈ 13 à 16 mm.

**Vérification de la troncature** (§11) :
```bash
python3 essai_echelon.py --ros-args -p use_sim_time:=false -p v_step:=0.129 -p w_step:=0.509 -p log_path:=echelon_trunc.csv
python3 analyse_echelon.py echelon_trunc.csv | grep -E "GAIN STATIQUE"
```
Attendu : ≈ 0,93 pour les deux axes (le robot applique 0,12 m/s et 0,50 rad/s).

### Étape 3 : suivi sans boucle interne  ✅

**But** : la référence de comparaison.

Cercle R = 0,3 m, v = 0,12 m/s (robot posé sur son départ) :
```bash
python3 tracking_node.py --ros-args -p use_sim_time:=false -p anchor:=robot -p rate:=20.0 \
  -p traj:=circle -p radius:=0.3 -p v_ref:=0.12 -p duration:=40.0 \
  -p ky:=30.0 -p kphi:=6.0 -p quant_mode:=sd -p log_path:=reel_r30_v12_sd.csv
python3 analyse_log.py reel_r30_v12_sd.csv
```
Huit : remplacer par `-p traj:=eight -p a:=0.4 -p W:=0.2 -p duration:=35.0`.
Cercle R = 0,2 m : `-p radius:=0.2 -p v_ref:=0.10 -p duration:=30.0`.

**Résultats attendus** : erreur moyenne **≈ 5 mm** (7 mm sans `quant_mode:=sd`), maximum ≈ 22 mm, erreur de
cap moyenne ≈ 0,5°. Le robot s'arrête de lui-même à la fin.
**Critère** : erreur moyenne < 10 mm. Utiliser **toujours `quant_mode:=sd`** pour les essais « sans boucle
interne » : c'est la base de comparaison équitable.

### Étape 4 : valider l'odométrie au sol  ✅

![Protocole de mesure au sol](docs/figures/fig_protocole_sol.png)

**But** : savoir si l'erreur de 5 mm mesurée dans le repère `/odom` correspond à la réalité.
**Repérage** : coller du scotch au sol contre l'**avant de chaque roue**, perpendiculairement à l'avance.
Ne plus toucher au robot.

*Essai A, trois tours* (zone libre 1 m × 1 m) :
```bash
python3 tracking_node.py --ros-args -p use_sim_time:=false -p anchor:=robot -p rate:=20.0 \
  -p traj:=circle -p radius:=0.3 -p v_ref:=0.12 -p duration:=47.1 \
  -p ky:=30.0 -p kphi:=6.0 -p quant_mode:=sd -p log_path:=sol_3tours.csv
python3 odom_sol.py sol_3tours.csv --ros          # robot arrêté : donne l'écart attendu selon l'odométrie
```
Mesurer au ruban l'écart scotch → même point de la roue (gauche et droite, moyenne).

*Essai B, distance* (1 m libre devant) :
```bash
python3 essai_echelon.py --ros-args -p use_sim_time:=false -p v_step:=0.15 -p w_step:=0.0 -p log_path:=sol_distance.csv
python3 odom_sol.py sol_distance.csv --ros
```
**Lecture** : l'écart au sol vaut à peu près *longueur parcourue × erreur d'échelle*. Chaque centimètre d'écart
supplémentaire sur 3 tours vaut ≈ 0,18 % d'erreur. **Critère** : écart de moins de 5 mm avec la valeur
odométrique (essai A), rapport réel / odométrie entre 0,97 et 1,03 (essai B).
**Obtenu** : voir le [§7](#7-résultats-obtenus).

### Étape 5 : boucle interne FNTSM  ✅

**But** : mesurer l'apport de la boucle interne, sans puis avec, dans trois situations.

```bash
B="-p traj:=circle -p anchor:=robot -p radius:=0.3 -p v_ref:=0.12 -p ky:=30.0 -p kphi:=6.0 -p rate:=20.0 -p duration:=40.0 -p quant_mode:=sd"
```
| Situation | Commandes (ajouter `-p log_path:=...`) |
|---|---|
| **Nominal** | `$B` / `$B -p inner_loop:=fntsm` |
| **Biais** de +0,06 rad/s sur w, de 10 à 25 s | `$B -p pert_w_bias:=0.06 -p pert_t0:=10.0 -p pert_t1:=25.0` (avec ou sans `-p inner_loop:=fntsm`) |
| **Gain angulaire ×0,8** dès 10 s | `$B -p pert_w_gain:=0.8 -p pert_t0:=10.0 -p pert_t1:=1000.0` (avec ou sans `-p inner_loop:=fntsm`) |

Comparaison :
```bash
python3 compare_fntsm.py fntsm_gainw_sans.csv fntsm_gainw_avec.csv --t0 10 --t1 100
```
**Résultats attendus** (gain ×0,8) : erreur moyenne ≈ 24 mm sans, ≈ 12 mm avec ; colonne `effet` ≈ −0,105 sans,
≈ −0,064 avec (rad/s). Les perturbations sont bornées dans le nœud (biais w ±0,3 rad/s, biais v ±0,05 m/s,
gains entre 0,5 et 1,5).
**Attention** : l'erreur loggée avec boucle interne descend à environ 1 mm en nominal sans que le suivi réel
soit à 1 mm (la pose `/odom` est vieillie ; le simulateur suppose 40 ms, non mesuré). Comparer plutôt
l'erreur sous perturbation et la colonne `effet`.

### Étape 6 : réduire l'agitation de la commande  ✅

**Constat** (§7) : la boucle interne rend la commande 5 à 8 fois plus agitée sur le robot (variation de w de
0,027 rad/s par pas en gain ×0,8, soit plus de 2 centièmes).
**Cause (simulation, bruit de pose de 1 mm)** : le bruit de la pose `/odom` entre par la consigne de Kanayama
(`ky = 30`), puis la boucle interne l'amplifie par `(1 + τ·k1)` et par la dérivée de la consigne. Même avec une
mesure de vitesse parfaite, l'agitation en w ne baisse que de 0,0118 à 0,0105 : le bruit de la mesure de vitesse
n'est pas le coupable.
**Remède** : deux filtres passe-bas, `corr_tau = 0,2 s` sur la correction et `dvd_tau = 0,3 s` sur la dérivée de la
consigne. Ils lissent le bruit sans toucher à la correction lente des perturbations.

| Simulation (bruit de pose 1 mm, 3 tirages) | sans boucle | boucle actuelle | **boucle filtrée** |
|---|---|---|---|
| Agitation de w (rad/s par pas) | 0,0044 | 0,0118 | **0,0065** (−45 %) |
| Agitation de v (m/s par pas) | 0,0020 | 0,0037 | **0,0025** (−32 %) |
| Gain w ×0,8 : erreur moyenne loggée / vraie | 24,5 / 23,9 mm | 11,8 / 12,1 mm | **11,8 / 12,2 mm** |
| Choc de w : pic de l'erreur vraie | 13,9 mm | 11,8 mm | **11,9 mm** |

Le gain en erreur est conservé. Le plancher d'agitation est celui du « sans boucle interne » (bruit de pose
du Kanayama). Les valeurs par défaut de `tracking_node` n'ont **pas** changé (`corr_tau:=0.0`, `dvd_tau:=0.15`) :
les essais déjà faits restent comparables.

**Essai de confirmation sur le robot** (2 essais de 40 s ; zone libre, main prête pour l'arrêt) :
```bash
B="-p traj:=circle -p anchor:=robot -p radius:=0.3 -p v_ref:=0.12 -p ky:=30.0 -p kphi:=6.0 -p rate:=20.0 -p duration:=40.0 -p quant_mode:=sd"
G="-p pert_w_gain:=0.8 -p pert_t0:=10.0 -p pert_t1:=1000.0"
F="-p inner_loop:=fntsm -p corr_tau:=0.2 -p dvd_tau:=0.3"      # configuration retenue (contient inner_loop : ne pas la combiner avec un autre inner_loop)
python3 tracking_node.py --ros-args $B $G $F -p log_path:=fntsm_gainw_filtre.csv
python3 tracking_node.py --ros-args $B $F -p log_path:=fntsm_nominal_filtre.csv
python3 compare_fntsm.py fntsm_gainw_sans.csv fntsm_gainw_avec.csv fntsm_gainw_filtre.csv --t0 10 --t1 100
python3 compare_fntsm.py fntsm_nominal_sans.csv fntsm_nominal_avec.csv fntsm_nominal_filtre.csv --t0 10 --t1 25
```
**Résultat sur le robot : critère atteint** (agitation de w en gain ×0,8 divisée par 4,6, erreur moyenne 11,4 mm).

![Agitation de la commande](docs/figures/fig_agitation.png)

| Robot réel (un essai par colonne) | sans boucle | avec boucle | **avec filtres** |
|---|---|---|---|
| Nominal : erreur moyenne loggée | 5,7 mm | 1,6 mm | 1,8 mm |
| Nominal : agitation de w / de v | 0,0029 / 0,0021 | 0,0153 / 0,0043 | **0,0078 / 0,0039** (−49 % / −9 %) |
| Gain w ×0,8 : erreur moyenne | 23,1 mm | 11,5 mm | **11,4 mm** |
| Gain w ×0,8 : déviation de vitesse (`effet`) | −0,105 rad/s | −0,064 | **−0,063** |
| Gain w ×0,8 : agitation de w / de v | 0,0035 / 0,0027 | 0,0270 / 0,0146 | **0,0059 / 0,0029** (−78 % / −80 %) |

Le rejet de la perturbation est **identique** (`effet` −0,064 → −0,063) : les filtres ne coûtent rien en
robustesse. La prédiction du simulateur (−45 % sur w) est confirmée en nominal (−49 %) et dépassée en gain ×0,8.
**Réserves** : un seul essai par cas ; l'agitation de v de l'essai « avec boucle » en gain ×0,8 (0,0146) n'est
pas reproduite par le simulateur ni vue en nominal, donc en partie accidentelle : le chiffre « −80 % » est à
prendre avec prudence (refaire `fntsm_gainw_avec.csv` une fois pour le vérifier). Le pic de l'erreur (24,8 mm
contre 22,6 mm) est dans le bruit d'un essai. L'erreur loggée de 1,8 mm en nominal reste en partie un artefact
de la pose vieillie (§7).

### Étape 7 : autres perturbations et huit  ✅

**But** : vérifier que l'apport de la boucle interne (configuration retenue `$F`) tient pour un gain linéaire
dégradé, un choc, et une trajectoire à courbure variable. 6 essais de 40 s (zone libre ; huit : 1,2 m × 1,2 m).
```bash
# (B, F : définis à l'étape 6)
B8="-p anchor:=robot -p ky:=30.0 -p kphi:=6.0 -p rate:=20.0 -p quant_mode:=sd"
GV="-p pert_v_gain:=0.8 -p pert_t0:=10.0 -p pert_t1:=1000.0"      # gain linéaire x0,8 dès 10 s
CH="-p pert_w_bias:=0.3 -p pert_t0:=15.0 -p pert_t1:=15.6"         # choc de w : +0,3 rad/s pendant 0,6 s
E8="-p traj:=eight -p a:=0.4 -p W:=0.2 -p duration:=35.0"
python3 tracking_node.py --ros-args $B $GV    -p log_path:=fntsm_gainv_sans.csv
python3 tracking_node.py --ros-args $B $GV $F -p log_path:=fntsm_gainv_filtre.csv
python3 tracking_node.py --ros-args $B $CH    -p log_path:=fntsm_choc_sans.csv
python3 tracking_node.py --ros-args $B $CH $F -p log_path:=fntsm_choc_filtre.csv
python3 tracking_node.py --ros-args $B8 $E8    -p log_path:=fntsm_huit_sans.csv
python3 tracking_node.py --ros-args $B8 $E8 $F -p log_path:=fntsm_huit_filtre.csv
python3 compare_fntsm.py fntsm_gainv_sans.csv fntsm_gainv_filtre.csv --t0 10 --t1 100
python3 compare_fntsm.py fntsm_choc_sans.csv fntsm_choc_filtre.csv --t0 15 --t1 15.6
python3 compare_fntsm.py fntsm_huit_sans.csv fntsm_huit_filtre.csv --t0 10 --t1 25
```
**Valeurs attendues** (simulateur, même code que le nœud, bruit de pose 1 mm, erreurs loggées) :

| Situation | sans boucle interne | avec boucle + filtres |
|---|---|---|
| Gain v ×0,8 : erreur moyenne / pic / `dv` | 14,5 mm / 20,7 mm / −0,024 m/s | 9,9 mm / 16,0 mm / −0,016 m/s |
| Choc de w : erreur moyenne / pic / `effet` | 6,4 mm / 13,7 mm / +0,207 rad/s | 2,3 mm / 12,1 mm / +0,176 rad/s |
| Huit : erreur moyenne / max | 8,4 mm / 23,5 mm | 2,5 mm / 22,3 mm |

L'apport attendu est **modeste** sur le choc (le filtre de 0,2 s retarde la correction) et sur le gain linéaire
(la boucle rejette environ un tiers du déficit de v) ; l'erreur moyenne « avec boucle » en nominal ou en huit est
en partie un artefact de la pose vieillie. Le huit sans boucle interne a mesuré 8 mm sur le robot (simulateur : 8,4).
**Critère** : l'erreur moyenne avec boucle interne n'est pas supérieure à celle sans boucle interne dans les trois
situations.

**Résultat sur le robot : critère atteint** (gain v : 14,9 → 10,1 mm ; choc : 5,9 → 2,3 mm ; huit : 8,1 → 2,6 mm) ;
analyse détaillée au [§7](#les-six-situations-robot-réel-étape-7).

### Étape 8 : observateur de perturbation (extension du projet)  ✅ en simulation

**Pourquoi.** Sur le robot, le terme glissant de la boucle interne ne rejette qu'une fraction de la perturbation
(rapport mesuré 0,61 en angulaire, 0,67 en linéaire : §8). Il agit comme une correction proportionnelle et n'annule
jamais une perturbation constante. L'article (d'après son résumé) n'a pas d'observateur : c'est donc une **extension
du projet**, à présenter comme telle, et à comparer à la boucle de l'article adaptée.

**Principe** (`inner_loop.py`, classe `AxisDOB`). Le modèle nominal identifié (K, retard td, constante τ) est
piloté par la commande que le contrôleur a lui-même envoyée. L'écart entre la vitesse mesurée et la sortie de ce
modèle, divisé par K et filtré (constante `dob_tau`), estime la perturbation équivalente sur la commande :

> `ŷ = P_n · u_envoyée` ; `d̂ = Q(s) · (y − ŷ) / K` avec `Q = 1/(dob_tau·s + 1)` ; `u = u_eq + u_r − d̂`

En régime établi, `d̂` égale la perturbation et l'erreur statique s'annule (action intégrale implicite). Le modèle
est piloté par la commande **avant** perturbation : la perturbation est inconnue du contrôleur.

**Variantes** (paramètre `inner_loop` du nœud) : `none` (rien), `ff` (inversion du modèle seule), `fntsm`
(inversion + terme glissant de l'article), `dob` (inversion + observateur), `fntsm_dob` (les trois). Elles servent à
**séparer** ce qui vient de chaque brique (ablation).

**Résultats en simulation** (le vrai `tracking_node.py` rejoué dans un harnais ROS factice, 5 tirages de bruit, bruit
de pose 1 mm, filtres `corr_tau 0.2`, `dvd_tau 0.3`, `dob_tau 0.3`). Erreur de position **réelle** moyenne (mm) :

| Cas | sans | inversion seule | FNTSM | observateur seul | FNTSM + observateur |
|---|---|---|---|---|---|
| nominal | 6,6 | 4,8 | 4,8 | 4,9 | 4,9 |
| biais w +0,06 rad/s | 8,3 | 8,9 | 7,0 | 5,0 | 4,9 |
| choc w 0,3 rad/s, 0,6 s | 7,0 | 5,7 | 5,3 | 5,0 | 4,9 |
| gain linéaire ×0,8 | 11,2 | 11,6 | 7,8 | 4,9 | 4,8 |
| gain angulaire ×0,8 | 23,9 | 18,5 | 12,2 | 5,0 | 4,9 |

![Ce que chaque brique apporte](docs/figures/fig_variantes_sim.png)

Déviation de **vitesse** causée par la perturbation (rad/s pour w, m/s pour v ; indépendante de l'âge de la pose) :

| Cas | sans | inversion seule | FNTSM | observateur seul | FNTSM + observateur |
|---|---|---|---|---|---|
| biais w | +0,060 | +0,056 | +0,035 | +0,002 | +0,001 |
| gain angulaire ×0,8 | −0,105 | −0,099 | −0,063 | −0,001 | −0,001 |
| gain linéaire ×0,8 | −0,030 | −0,029 | −0,021 | 0,000 | 0,000 |
| choc w (pendant 0,6 s) | +0,204 | +0,204 | +0,178 | +0,168 | +0,147 |

(Le FNTSM seul redonne −0,063 rad/s en gain angulaire : c'est la valeur mesurée sur le robot, −0,063.)

![Observateur : estimation de la perturbation](docs/figures/fig_observateur_sim.png)

**Lecture (simulation, à confirmer sur le robot par l'étape 9)**
- **Le gain en nominal vient de l'inversion du modèle** (`u_eq`), pas du terme glissant : « inversion seule »
  donne le même 4,8 mm que le FNTSM. À dire tel quel dans le rapport.
- **Le terme glissant** ne sert qu'en cas de perturbation durable et la rejette partiellement
  (gain angulaire : 18,5 → 12,2 mm).
- **L'observateur** annule les perturbations durables : l'erreur revient au plancher du cas nominal (≈ 5 mm).
- **Ce plancher de 4,8 mm vaut `v × âge de la pose` (0,12 × 0,04)** : c'est une limite du capteur (pose `/odom`
  vieillie, âge supposé et non mesuré), pas de la commande. Une prédiction de pose la réduirait ; elle n'est pas
  implémentée (il faudrait d'abord mesurer l'âge).
- **Aucune variante ne rejette le choc de 0,6 s** : il est plus court que la réaction de l'observateur
  (`dob_tau` 0,3 s + retard 0,15 s). Un `dob_tau` plus petit (0,1 s) réduit un peu la déviation (+0,14 contre +0,20)
  mais augmente l'agitation : compromis retenu, 0,3 s.
- **Robustesse au modèle** (simulation, `dob_tau 0.4`, plante différente du modèle du contrôleur) : en nominal,
  l'erreur réelle de l'observateur seul reste à 5,1 mm (K −10 %), 4,9 (K +10 %), 5,1 (retard +0,05 s), 5,3
  (retard +0,10 s), contre 13,4 ; 11,0 ; 6,8 ; 7,0 mm sans boucle interne.
- **Agitation** de w : 0,0061 (observateur seul) à 0,0070 (FNTSM + observateur) rad/s par pas, contre 0,0045 sans boucle
  interne.

**Risques sur le robot réel** (à surveiller à l'étape 9) : bruit de mesure amplifié, glissement des roues (invisible
à l'odométrie, donc non compensé), dépassement du plafond de roue (la compensation ajoute jusqu'à 0,06 m/s et
0,30 rad/s : bornes dans le code), erreur de retard du modèle. L'observateur n'agit qu'au bout de `dob_hold` = 0,5 s.

**Essai unitaire sur le robot** (à faire avant la campagne). Attention : `$F` de l'étape 6 contient déjà
`inner_loop:=fntsm` ; on définit donc ici `FF`, les filtres seuls, pour ne pas écraser `fntsm_dob`.
```bash
source ~/projet_fntsm/env.sh
cd ~/projet_fntsm/src/tb3_fntsm/scripts
B="-p traj:=circle -p anchor:=robot -p radius:=0.3 -p v_ref:=0.12 -p ky:=30.0 -p kphi:=6.0 -p rate:=20.0 -p duration:=40.0 -p quant_mode:=sd"
FF="-p corr_tau:=0.2 -p dvd_tau:=0.3"
python3 tracking_node.py --ros-args $B -p log_extra:=true -p inner_loop:=fntsm_dob $FF -p dob_tau:=0.3 \
    -p pert_w_gain:=0.8 -p pert_t0:=10.0 -p pert_t1:=1000.0 -p log_path:=essai_dob_gainw.csv
python3 compare_fntsm.py fntsm_gainw_sans.csv fntsm_gainw_filtre.csv essai_dob_gainw.csv --t0 10 --t1 100
```
Le nœud doit afficher `boucle interne fntsm_dob (corr_tau 0.2, dvd_tau 0.3, dob_tau 0.3)` : sinon l'observateur n'est
pas actif.
**Attendu** : colonne `effet` ≈ −0,001 au lieu de −0,063 ; erreur loggée ≈ 2 mm ; colonnes `dh_v`, `dh_w` ≈ la
perturbation estimée. **Si l'essai est instable ou plus agité** : `Ctrl+C`, noter le comportement, ne pas lancer
la campagne avec cette variante.

### Étape 9 : campagne d'essais répétés  ⬜

**But.** Les résultats des étapes 5 à 7 sont **un essai par cas**. Pour des conclusions solides il faut :
des **répétitions** (moyenne, écart-type, intervalle de confiance), un **ordre aléatoire** (la batterie, le sol et la
température dérivent), des comparaisons **par paires**, et une **ablation** (que vaut chaque brique ?).

**Plan** (par défaut : 4 cas × 3 configurations × 5 blocs = 60 essais, environ 1 h) :

| Cas | Perturbation | Configurations comparées |
|---|---|---|
| `nominal` | aucune | `sans`, `fntsm`, `fntsm_dob` |
| `biais_w` | +0,06 rad/s sur w de 10 à 25 s | idem |
| `gain_w` | gain angulaire ×0,8 dès 10 s | idem |
| `gain_v` | gain linéaire ×0,8 dès 10 s | idem |

Un **bloc** = un essai de chaque (cas, configuration) dans un ordre mélangé ; un cercle de **3 tours exacts**
(47,1 s) ramène le robot à son point de départ, l'arène ne dérive donc pas.

```bash
cd ~/projet_fntsm/src/tb3_fntsm/scripts
source ~/projet_fntsm/env.sh
chmod +x run_campagne.sh
DRY=1 ./run_campagne.sh 1                 # 1. vérifier les commandes, sans robot
./run_campagne.sh 5 campagne              # 2. campagne : 60 essais (pause entre blocs ; Ctrl+C = arrêt sûr)
python3 analyse_campagne.py campagne --fig ../../docs/figures/fig_campagne     # 3. statistiques et figures
```
- **Reprise** : relancer la même commande ; les essais déjà faits ne sont pas refaits.
- **Plus court** : `./run_campagne.sh 3` (36 essais, ~40 min). Avec 3 répétitions l'intervalle de confiance est large
  (Student, 2 degrés de liberté : ± 4,3 écarts-types/√3).
- **Complète, avec ablation** (125 essais, ~2 h 10, à répartir sur plusieurs séances) :
  `CASES="nominal biais_w gain_w gain_v choc_w" CONFIGS="sans ff fntsm dob fntsm_dob" ./run_campagne.sh 5 campagne_complete`
- **Ne pas toucher** au robot ni au sol entre les essais ; garder la zone libre (0,6 m + 0,5 m de marge) ; batterie
  > 11 V (la remplacer entre deux blocs si besoin, et le noter).

**Lecture de l'analyse** (`analyse_campagne.py`) : par (cas, configuration), la moyenne, l'écart-type et l'IC95 ; par
paires (même bloc), la différence moyenne, son IC95, la variation en % et le nombre de paires où la configuration
est meilleure ; la sensibilité de l'erreur corrigée à l'âge supposé de la pose (0, 40, 80 ms).
- **Métrique principale pour conclure : la déviation de vitesse** (`effet`), indépendante de l'âge de la pose.
- L'erreur loggée **sous-estime** l'erreur réelle avec boucle interne (le simulateur : 1,7 loggée pour 4,8 réelle
  en nominal). L'erreur corrigée suppose 40 ms (validé sur simulation : 4,9 contre 4,8 mm réel) et en dépend
  fortement : le tableau de sensibilité dit si la conclusion tient pour un âge de 0 à 80 ms.
- « IC exclut 0 » signifie que l'effet se distingue du hasard à 95 % ; ce n'est pas une preuve de causalité
  (un robot, un sol, une session).

**Attendu** (simulation ; l'incertitude réelle sera **bien plus large** : la simulation n'a que le bruit de
mesure, sans dérive de batterie ni de sol). Déviation de vitesse, voir le tableau de l'étape 8 ; erreur corrigée
(40 ms) : sans 30 / FNTSM 15 / FNTSM + observateur 5 mm en gain angulaire.
**Critères de succès** : (i) FNTSM contre sans : l'IC de la déviation de vitesse exclut 0 en gain_w et gain_v ;
(ii) FNTSM + observateur contre FNTSM : amplitude de la déviation réduite de plus de 80 % (simulation : 97 à 99 %) ;
(iii) agitation de w du même ordre que celle du FNTSM filtré (≈ 0,006 à 0,008 rad/s par pas). **Si (ii) échoue sur le robot**, ce n'est pas un échec du
projet mais un résultat : le modèle du robot diffère de la simulation ; relever `dh_w` et l'écart de retard.

<!-- Après la campagne, décommenter : ![Résultats de la campagne](docs/figures/fig_campagne_erreur.png) -->
*(La figure `docs/figures/fig_campagne_erreur.png` est produite par l'analyse ; elle sera ajoutée ici après la campagne.)*

### Étape 10 : perturbations physiques et mesure au sol  ⬜

**But.** Jusqu'ici, toutes les perturbations sont **injectées par logiciel** sur la commande. Pour tester la
boucle interne face à de vraies perturbations, et les mesurer sans se fier à l'odométrie.

**Limite à connaître (à citer dans le rapport).** L'odométrie vient des encodeurs des roues (et du gyroscope pour le
cap) : **un glissement de roue n'est pas vu**. Ni la boucle interne, ni l'observateur, ni l'erreur loggée ne le
perçoivent ; seule la mesure au sol le montre. Une charge ou un frottement modéré est probablement en bonne partie
compensé par la régulation de vitesse des roues de la carte : l'effet attendu est **faible, et il faut le mesurer
plutôt que le supposer**.

**Perturbations proposées** (dans cet ordre ; une seule à la fois ; en dessous de la charge maximale du Burger) :

| Cas | Mise en place | Ce qu'elle change |
|---|---|---|
| `charge` | 0,5 puis 1 kg (masses fixées au ruban adhésif, **centrées et au plus bas**, rien qui dépasse) | charge des moteurs, inertie |
| `tapis` | bande de tapis ou de tapis de yoga d'environ 0,5 × 0,3 m posée en travers du cercle, **bords scotchés et biseautés** pour éviter l'accrochage d'une roue | frottement variable, risque de glissement, une fois par tour |
| `seuil` | passe-câble ou règle plate de 3 à 5 mm, scotché en travers du cercle | choc physique, une fois par tour |

Ne pas utiliser de pente : risque de chute du robot, câbles et sol à surveiller. Rester près du robot, main
disponible pour le `Ctrl+C`.

**Mesure de vérité terrain, sans caméra** (3 tours exacts : le robot revient à son point de départ) :
1. Avant chaque essai, **marquer au ruban adhésif** la position des deux roues au départ.
2. Après l'arrêt, **mesurer au ruban** l'écart entre le repère et la position finale de chaque roue ; prendre la
   moyenne (même protocole qu'à l'étape 4). Noter dans `campagne_xxx/ecarts_sol.csv`, une ligne par essai :
   `cas,config,rep,ecart_mm` (ex. `tapis,fntsm_dob,02,18`).
3. `run_campagne.sh` lit lui-même la pose finale `/odom` après l'arrêt (`odom_final.csv`) ; l'analyse en tire
   l'écart de fermeture **odométrique**. **La différence entre l'écart au sol et l'écart odométrique est le
   glissement cumulé** que ni l'odométrie ni nos commandes ne voient.
   *(La lecture de la pose finale par `ros2 topic echo` n'a pas pu être testée hors du robot : si `odom_final.csv`
   n'est pas écrit, utiliser `python3 odom_sol.py <log> --ros` comme à l'étape 4.)*

**Option, si une caméra est disponible** (smartphone sur trépied, au-dessus de l'arène) : un marqueur de couleur sur
le robot, suivi image par image avec OpenCV, donnerait la trajectoire réelle à quelques millimètres, donc la
vraie erreur de suivi (et l'âge réel de la pose). À demander si l'équipe le souhaite : un script de suivi vidéo reste
à écrire.

**Plan et commandes** (3 répétitions, 3 configurations, par perturbation : 9 essais, ~10 min chacune) :
```bash
# 1. mettre en place la perturbation (par exemple le tapis), puis :
CASES="tapis" CONFIGS="sans fntsm fntsm_dob" ./run_campagne.sh 3 campagne_tapis
# 2. mesurer l'écart au sol après chaque essai et le noter dans campagne_tapis/ecarts_sol.csv
# 3. analyse :
python3 analyse_campagne.py campagne_tapis --fig ../../docs/figures/fig_campagne_tapis
```
Faire d'abord **un essai à blanc** sans perturbation (`nominal`, ruban en place) pour vérifier le protocole de mesure.
Pour `charge` et `seuil`, remplacer `tapis` par le nom du cas. **Résultat à rapporter honnêtement, même nul** :
« la charge de 1 kg ne dégrade pas le suivi de plus de x mm » est une conclusion valable.

### Étape 11 : simulations de référence  ✅

```bash
python3 robot_model_sim.py --comp sd                    # 4 essais : simulation contre réel
python3 inner_loop_robot_sim.py --seeds 5               # sans / avec boucle interne, 5 perturbations
python3 inner_loop_robot_sim.py --seeds 5 --pose-noise 1.0   # avec le bruit de pose observé sur le robot
# les cinq variantes de boucle interne, avec la configuration retenue (filtres) :
python3 inner_loop_robot_sim.py --variants none,ff,fntsm,dob,fntsm_dob --pose-noise 1 --dvd-tau 0.3 --corr-tau 0.2 --seeds 5
# robustesse à une erreur de modèle (la plante diffère du modèle identifié) :
python3 inner_loop_robot_sim.py --variants none,fntsm,dob --pose-noise 1 --dvd-tau 0.3 --corr-tau 0.2 --plant-k 0.9
python3 inner_loop_robot_sim.py --variants none,fntsm,dob --pose-noise 1 --dvd-tau 0.3 --corr-tau 0.2 --plant-td 0.10
```

### Étape 12 : sauvegarde git

```bash
cd ~/projet_fntsm/src
git config user.name "Votre Nom"            # local (sans --global : la machine est partagée)
git config user.email "votre.mail@exemple.fr"
git add README.md docs tb3_fntsm/scripts/*.py tb3_fntsm/scripts/*.sh tb3_fntsm/scripts/*.csv tb3_fntsm/scripts/campagne*
git commit -m "message clair"
git push                                     # identifiant GitHub + jeton : ne JAMAIS le coller dans un chat ou un fichier
```

### Étape 13 : rapport  ⬜

Plan et matériaux : [§8](#8-adaptation-de-larticle-et-comparaison) (adaptation justifiée, observateur en extension),
[§7](#7-résultats-obtenus) (chiffres, limites de validité), [§11](#11-pièges-rencontrés-et-dépannage) (constats
d'ingénierie). Les résultats des étapes 9 et 10 (statistiques, ablation, perturbations physiques) en sont le cœur
scientifique : à ne rédiger qu'après les avoir obtenus.

---

## 7. Résultats obtenus

### Identification et suivi sans boucle interne

| Mesure | Valeur |
|---|---|
| Gain linéaire / angulaire (échelons, 5 essais) | **0,997 / 0,947** |
| Retard équivalent td + τ, linéaire / angulaire | ≈ 165 ms / ≈ 130 ms |
| Cercle R = 0,3 m, v = 0,12 m/s, 40 s | 7 mm moyenne (5 mm avec `quant_mode:=sd`), max 22 mm |
| Cercle R = 0,3 m, 3 tours | 6 mm moyenne, 25 mm max, 4 mm final |
| Cercle R = 0,2 m, v = 0,10 m/s | 9 mm |
| Huit a = 0,4 m | 8 mm |
| Cercle R = 0,3 m, v = 0,15 m/s | 66 mm (réserve de roue insuffisante, §5) |

### Odométrie validée au sol

| Essai | Odométrie | Mesure au sol | Écart |
|---|---|---|---|
| A : fermeture après 3 tours | 23,9 mm | ≈ 22 mm | −2 mm (< 0,1 % d'erreur d'échelle) |
| B : ligne droite | 0,593 m | 0,596 m | rapport 1,005 |

L'erreur de position mesurée dans le repère `/odom` correspond donc à la réalité à moins de 0,5 % près.
Non mesuré : l'**âge de la pose** `/odom` (40 ms supposés dans le simulateur).

### Boucle interne FNTSM adaptée, robot réel

![Résultats réels et simulés](docs/figures/fig_resultats_boucle_interne.png)

| Situation | Sans boucle interne | Avec boucle interne |
|---|---|---|
| Nominal : erreur moyenne loggée | 5,7 mm | 1,6 mm (artefact en partie : voir §6, étape 5) |
| Biais w +0,06 rad/s : erreur moyenne | 6,8 mm | 5,0 mm |
| Biais w : déviation de vitesse (`effet`) | +0,057 rad/s | +0,035 rad/s |
| **Gain w ×0,8 : erreur moyenne** | **23,1 mm** | **11,5 mm** |
| Gain w ×0,8 : pic | 38,2 mm | 22,6 mm |
| Gain w ×0,8 : déviation de vitesse (`effet`) | −0,105 rad/s | −0,064 rad/s |
| Agitation de w, nominal (rad/s par pas) | 0,0029 | 0,0153 |
| Agitation de w, gain ×0,8 (rad/s par pas) | 0,0035 | 0,027 |

![Simulation, gain dégradé](docs/figures/fig_simu_gain_w.png)

**Lecture**
- **Apport net sous perturbation durable** : l'erreur est divisée par 2 ; le simulateur l'avait prédit (24,4 → 11,6 mm).
- **Rejet partiel, conforme à la théorie** : la boucle interne rejette 39 % de la déviation de vitesse.
  La formule du §8 prédit 38 % (rapport 0,62) et on mesure 39 % (rapport 0,61).
- **Perturbations brèves** (biais de 15 s) : amélioration modeste (9,4 → 8,4 mm dans la fenêtre).
- **Coût** : commande plus agitée ; corrigé par deux filtres passe-bas (étape 6, figure ci-dessus).
- Le simulateur sous-estimait l'agitation : il n'avait pas de bruit sur la pose. Avec 1 mm de bruit il retrouve
  l'ordre de grandeur (v : 0,0037 contre 0,0043 réel ; w : 0,0118 contre 0,0153 réel).

### Les six situations, robot réel (étape 7)

| Situation | Sans boucle interne | Avec boucle + filtres | Variation | Simulation (sans → avec) |
|---|---|---|---|---|
| Nominal | 5,7 mm | 1,8 mm | −68 % | 6,1 → 1,7 |
| Biais de w, +0,06 rad/s | 6,8 mm | 5,0 mm (*) | −26 % | 7,2 → 4,4 |
| Choc de w, 0,3 rad/s pendant 0,6 s | 5,9 mm | 2,3 mm | −61 % | 6,4 → 2,3 |
| Gain linéaire ×0,8 | 14,9 mm | 10,1 mm | −32 % | 14,5 → 9,9 |
| Gain angulaire ×0,8 | 23,1 mm | 11,4 mm | −51 % | 24,5 → 11,8 |
| Huit (nominal) | 8,1 mm | 2,6 mm | −68 % | 8,5 → 2,5 |

(*) mesuré sans les filtres ; essai à refaire avec `corr_tau:=0.2 dvd_tau:=0.3` (optionnel).

**Lecture**
- **Le simulateur reproduit les six situations à 1,5 mm près** (erreur moyenne). Il est donc fiable pour prévoir
  les essais.
- **Perturbations durables** : l'apport est net. En gain angulaire, la déviation de vitesse passe de −0,105 à
  −0,063 rad/s (mesuré). En gain linéaire, la simulation prévoit −0,024 → −0,016 m/s ; la valeur mesurée est dans la
  colonne `dv` de votre sortie `compare_fntsm.py`.
- **Choc court (0,6 s) : pas de rejet.** Sur le robot, la déviation de vitesse pendant le choc n'est pas réduite par
  la boucle interne. La simulation le prévoyait (déviation de w pendant le choc : 0,207 sans, 0,176 avec, soit
  −15 % seulement) : le choc dure moins que le temps de réaction de la boucle (retard de 0,15 s, filtre de 0,2 s).
  L'erreur de position plus faible (5,9 → 2,3 mm) est l'effet de fond de la boucle interne, pas un rejet du choc :
  **ne pas le présenter comme tel**.
- **Erreur loggée contre erreur réelle** : en nominal, en choc et en huit, une partie de la baisse est un artefact de
  la pose vieillie. Le simulateur donne une erreur **réelle** de 8,6 → 3,6 mm (−58 %) pour le huit et de
  6,6 → 4,8 mm (−27 %) pour le cercle nominal, contre −68 % lus dans les logs.
- **Pics** : en gain linéaire, les pics réels (32,4 mm sans, 23,7 mm avec) dépassent ceux du simulateur (20,7 et
  16,0 mm), pour une réduction du même ordre (−27 % contre −23 %). La colonne `pic` est peu fiable : les essais
  sans boucle interne ont des pics de 18 mm même sans perturbation.
- **Agitation** de la commande : les filtres la ramènent à l'ordre du centième par pas (w, mesuré : 0,0153 → 0,0078
  en nominal et 0,0270 → 0,0059 en gain angulaire, sans filtres puis avec). En simulation, elle reste du même ordre
  qu'avec les filtres pour le choc (0,0072), le gain linéaire (0,0069) et le huit (0,0087).

### Limites de validité des résultats actuels

- **Un essai par cas** (étapes 5 à 7) : pas d'intervalle de confiance. L'étape 9 y remédie.
- **Erreur loggée, pas erreur réelle** : la pose `/odom` est vieillie (âge supposé 40 ms, non mesuré). Avec une
  boucle interne, l'erreur loggée sous-estime l'erreur réelle (simulation : 1,7 contre 4,8 mm en nominal).
  L'ordre des configurations en perturbation durable est robuste à cet âge ; l'écart en nominal ne l'est pas.
- **Perturbations injectées par logiciel** sur la commande : ce sont des perturbations d'actionneur, pas des
  perturbations physiques (étape 10).
- **Odométrie** : validée au sol en mouvement libre (< 0,1 % d'écart d'échelle) ; un glissement de roue n'y serait pas vu.
- **Un robot, un sol, une session** : pas de généralisation à d'autres robots ou à d'autres sols.
- **Simulateur** : validé sur des erreurs moyennes (à 1,5 mm près, six situations) ; moins bon sur les pics d'erreur.


---

## 8. Adaptation de l'article et comparaison

**Article.** Robot piloté en **tension**, modèle du **2ᵉ ordre** par axe, accélération mesurée :
`m·v'' = α·u − β·v' − ζ·v + d`. Surface FNTSM `s = e + λ·sig(ė)^γ` (1 < γ < 2) avec `e = v − v_d`, commande
`u = u_eq + u_r`, terme robuste `u_r = −m(k1·s + k2·sig(s)^ρ)`, `0 < ρ < 1`, gains `k_i = c_i × borne d'incertitude`.

**Notre robot.** Piloté en **vitesse** (`/cmd_vel`), 1ᵉʳ ordre avec retard : `τ·y' = K·u(t − td) − y + d`
(K = 0,997 / 0,947, τ + td ≈ 0,15 s), commande quantifiée au centième, vitesse `/odom` bruitée de ±22 %.

| Élément | Article | Notre adaptation | Justification |
|---|---|---|---|
| Entrée | tension | vitesse `/cmd_vel` | c'est l'interface réelle |
| Modèle | 2ᵉ ordre, `m v'' = …` | 1ᵉʳ ordre + retard, identifié aux échelons | mesuré (§7) |
| Surface | `s = e + λ sig(ė)^γ` | **`s = e`** | la vitesse est de degré relatif 1 : `ė` contient la commande `u` (boucle algébrique) ; réduction d'ordre, le terme non singulier disparaît |
| Commande équivalente | inverse du modèle, avec `v'`, `v` mesurés | `u_eq = (v_d + τ·v̇_d) / K`, **sans** la mesure | utiliser la mesure bruitée était nettement moins bon en simulation |
| Terme robuste | `−m(k1 s + k2 sig(s)^ρ)` | **conservé** : `u_r = −(τ/K)(k1 e + k2 sig(e)^ρ)`, ρ = 0,8 | c'est l'élément central de la commande FNTSM |
| Gains | `k_i = c_i × borne` | constants : `k1 = 5`, `k2 = 1,0` | les gains sont limités par le retard de 0,15 s et le bruit |
| Mesure | accélération mesurée | vitesse `/odom`, moyenne glissante sur 3 points, pics rejetés ; **aucune dérivation** de la mesure | bruit de ±22 % |
| Lissage près de 0 | seuil δ | δ = 0,01 (le pas de quantification) | continuité de la commande |
| Filtrage du bruit de pose | absent | filtres passe-bas `corr_tau`, `dvd_tau` (en test, étape 6) | le bruit de la pose `/odom` est amplifié par la boucle interne |
| Quantification | absente | `CmdQuantizer` (mode `sd`) | le robot tronque la commande au centième |

**Comportement de la boucle fermée (modèle exact)** : `ė = −k1·e − k2·sig(e)^ρ`, convergence en temps fini.
**Sur le robot** ce n'est pas exploitable : avec 0,15 s de retard et 1 cm/s de résolution, la loi se comporte
comme une correction **proportionnelle**, de gain τ·k1 ≈ 0,3 à 0,45 < 1. Elle rejette en régime établi une fraction

> `e_avec / e_sans = 1 / (1 + τ·(k1 + k2·|e|^(ρ−1)))`

soit 0,62 pour la vitesse angulaire (τ = 0,09 s), vérifié sur le robot (0,61), et 0,70 pour la vitesse linéaire
(τ = 0,06 s), mesuré 0,67. C'est la **limite** de l'adaptation :
elle réduit l'erreur sous perturbation durable sans l'annuler. Un gain plus élevé irait plus loin au prix d'une
commande plus agitée ; l'**observateur de perturbation** ci-dessous (action intégrale implicite) l'annule en régime
établi.

**Extension du projet, hors article : observateur de perturbation (DOB).** L'article, d'après son résumé, rejette les
perturbations par le seul terme glissant ; nous y ajoutons un observateur (étape 8, `AxisDOB`) et comparons quatre
variantes pour savoir **ce que chaque brique apporte** : inversion du modèle seule (`ff`), FNTSM adaptée (`fntsm`),
observateur seul (`dob`), FNTSM + observateur (`fntsm_dob`). En simulation, l'inversion du modèle explique à elle seule
le gain en nominal, le terme glissant ne rejette qu'une partie des perturbations durables, et l'observateur les annule ;
aucune variante ne rejette un choc plus court que sa réaction. Ces résultats sont à confirmer sur le robot (étape 9). À
présenter honnêtement : l'observateur est notre ajout, pas la méthode de l'article.

**Points à vérifier dans l'article** (notes de relecture de la reproduction, à confirmer avant de les citer) :
- équation (21) : signe de l'exposant de λ ;
- équation (48) : signe dans la surface NTSM ;
- en temps discret, la loi se stabilise sur un cycle limite d'amplitude `e* = (Ts / (2·λ·γ))^(3/2)`.

Gains de la remarque 1 de l'article, utilisés dans `inner_loop_sim.py` (robot de l'article, pas le nôtre) :
vitesse linéaire λ = 0,015, γ = 5/3, ρ = 0,8, c1 = 0,138, c2 = 0,281 ; angulaire λ = 0,009, c1 = 0,359, c2 = 0,734.

---

## 9. Paramètres du nœud `tracking_node`

Écrire les nombres décimaux **avec un point** (`rate:=20.0`, `pert_t0:=10.0`) : ROS refuse un entier pour un
paramètre décimal.

| Paramètre | Défaut | Rôle |
|---|---|---|
| `traj` | `circle` | `circle` ou `eight` |
| `anchor` | `odom` | `robot` : la trajectoire démarre à la pose du robot ; `odom` : pose `(x0, y0, phi0_deg)` dans le repère odom |
| `x0`, `y0`, `phi0_deg` | 0,3 ; 0,0 ; 90 | départ si `anchor:=odom` |
| `radius`, `v_ref` | 0,5 ; 0,15 | cercle (m, m/s) |
| `a`, `W` | 0,7 ; 0,2 | huit (m, rad/s) |
| `mode` | `hybrid` | `hybrid` (approche puis suivi) ou `article` |
| `kx`, `ky`, `kphi` | 1,7 ; 1,7 ; 1,5 | gains de Kanayama (**utiliser `ky:=30.0 kphi:=6.0`**) |
| `vmax`, `wmax` | 0,22 ; 2,84 | bornes |
| `v_roue_max`, `wheel_sep` | 0,20 ; 0,160 | saturation de roue et empattement |
| `quant_mode` | `none` | `none`, `round` ou `sd` (**utiliser `sd`**) |
| `inner_loop` | `none` | `none`, `ff` (inversion du modèle), `fntsm`, `dob` (inversion + observateur) ou `fntsm_dob` |
| `dob_tau`, `dob_hold` | 0,3 ; 0,5 | observateur : constante du filtre Q (s) ; délai avant application après l'engagement (s) |
| `k1`, `k2` / `k1v`, `k2v` | 5,0 ; 1,0 | gains de la boucle interne, axe angulaire / linéaire |
| `corr_tau`, `dvd_tau` | 0,0 ; 0,15 | filtres de la boucle interne (s) : correction et dérivée de la consigne (**configuration retenue : 0,2 et 0,3**) |
| `pert_t0`, `pert_t1` | 10,0 ; 25,0 | fenêtre de perturbation (s de suivi) |
| `pert_w_bias`, `pert_v_bias` | 0,0 | biais (rad/s, m/s) ; bornés à ±0,3 et ±0,05 |
| `pert_w_gain`, `pert_v_gain` | 1,0 | facteur sur la commande ; borné à 0,5 … 1,5 |
| `log_extra` | `false` | ajoute les colonnes de vitesse au log |
| `rate` | 50,0 | cadence (**utiliser `rate:=20.0`**, comme les essais) |
| `cmd_type` | `auto` | `auto`, `twist` ou `stamped` |
| `duration` | 60,0 | durée de suivi après engagement (s) |
| `log_path` | `tracking_log.csv` | fichier de log |

---

## 10. Format des fichiers de log

Suivi (`tracking_node.py`) : `t, state, x, y, phi, xr, yr, phir, xe, ye, phie, v_cmd, w_cmd`
(états `ALIGN`, `DRIVE`, `TURN`, `TRACK`). Colonnes ajoutées si boucle interne, perturbation ou `log_extra:=true` :
`vd, wd` (consignes de Kanayama), `v_meas, w_meas` (vitesses mesurées filtrées), `v_sent, w_sent` (commandes
envoyées après saturation et quantification). Avec une variante `dob` ou `fntsm_dob` : `dh_v, dh_w` (perturbation
estimée par l'observateur, en m/s et rad/s). `run_campagne.sh` écrit en plus `odom_final.csv` (pose `/odom` après
l'arrêt) ; `ecarts_sol.csv` (`cas,config,rep,ecart_mm`) se remplit à la main.
Échelon (`essai_echelon.py`) : `t, phase, v_cmd, w_cmd, t_change, x, y, phi, v_odom, w_odom`.
L'erreur loggée `hypot(xe, ye)` est celle que voit le contrôleur (pose `/odom` vieillie) : ce n'est pas la
vérité terrain.

---

## 11. Pièges rencontrés et dépannage

| Symptôme | Cause | Solution |
|---|---|---|
| Le robot tourne seul, `/odom` montre ≈ 0,3 rad/s à l'arrêt, erreurs de 100 mm | un autre robot publie sur `/cmd_vel` : **domaine 30 partagé** | domaine **47**, `source ~/projet_fntsm/env.sh`, `ros2 topic info /cmd_vel` doit donner 0 publieur |
| Le robot continue à tourner à la fin de l'essai | le gestionnaire Ctrl+C de ROS fermait le contexte avant l'envoi du zéro | corrigé : le nœud publie des zéros pendant ~1 s puis quitte |
| Vitesse linéaire réelle 6 % trop basse en suivi, mais gain 0,997 aux échelons | le robot convertit la commande en **entier de centièmes tronqué vers zéro** (`int32(v·100)` ; v = 0,129 → 0,12) | `quant_mode:=sd` (le simulateur reproduit alors les essais) |
| Cercle R = 0,3 m à 0,15 m/s : 66 mm | réserve de roue < 0,01 m/s (§5) | rester à `v_ref ≤ 0,12` sur R = 0,3 m |
| Erreur de paramètre au lancement | entier donné pour un décimal | `rate:=20.0`, `pert_t0:=10.0` |
| Les nouveaux paramètres sont ignorés | anciens fichiers encore utilisés | `grep -c "InnerLoop" tracking_node.py` doit afficher ≥ 3 ; recopier les fichiers |
| Vitesse `/odom` aberrante (pics à 125 rad/s, ±22 %) | bruit de l'odométrie du robot | moyenne glissante sur 3 points et rejet des pics (déjà dans le nœud) ; identifier sur les distances intégrées |
| Erreur loggée ≈ 1 mm avec la boucle interne | la pose vue par le contrôleur est vieillie (≈ 40 ms supposés) | juger sur l'erreur sous perturbation et la colonne `effet` |
| Erreur de suivi réelle ≈ 5 mm même avec la meilleure commande | plancher `v × âge de la pose` (0,12 m/s × 0,04 s) : l'âge de la pose `/odom` est supposé, pas mesuré | conclure sur la déviation de vitesse ; citer le tableau de sensibilité à l'âge ; mesurer l'âge (caméra) si possible |
| L'erreur loggée baisse beaucoup plus que l'erreur réelle avec la boucle interne | la boucle interne réagit à une pose vieillie : elle réduit l'erreur **vue**, pas l'erreur réelle | comparer l'erreur corrigée de l'âge et la déviation de vitesse (`analyse_campagne.py`) |
| Fermeture de 3 tours lue sur le log < mesure au sol | le log s'arrête au dernier ordre, le robot avance encore de ≈ 1,5 cm | `odom_sol.py … --ros` lit la pose après l'arrêt |

---

## 12. Sécurité

- Zone libre autour du robot (cercles : 1 m × 1 m ; huit : 1,2 m × 1,2 m), personne dans la zone.
- **Main prête à faire Ctrl+C** dans le terminal du nœud ; le nœud envoie alors des zéros et s'arrête.
- Arrêt d'urgence depuis un autre terminal :
  ```bash
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
  ```
- Ne jamais lancer deux nœuds de commande en même temps.
- Les perturbations sont bornées dans le nœud ; ne pas augmenter ces bornes sans en discuter.
- Ne rien modifier hors de `~/projet_fntsm` (pas de `.bashrc`, pas de `~/turtlebot3_ws`).

---

## 13. Journal d'avancement

| Date | Fait |
|---|---|
| 13/11 | Reproduction des résultats sur CO-ROBOT09, dossier `~/projet_fntsm`, domaine 47 |
| 13/11 | Identification (échelons), découverte de la troncature au centième, `quant_mode:=sd` : 5 mm |
| 13/11 | Simulateur du robot réel validé sur 5 essais |
| 13/11 | Boucle interne FNTSM adaptée et perturbations intégrées au nœud ; essais nominal, biais, gain ×0,8 |
| 13/11 | Odométrie validée au sol (3 tours : 22 mm contre 23,9 mm ; distance : rapport 1,005) |
| 13/11 | README et figures |
| 13/11 | Étape 7 sur le robot (gain linéaire, choc, huit) : erreurs moyennes à 1,5 mm du simulateur ; pas de rejet du choc court |
| 13/11 | Agitation de la commande : cause identifiée (bruit de pose), filtres `corr_tau`/`dvd_tau` ajoutés au nœud, **confirmés sur le robot** (agitation de w ÷ 2 en nominal, ÷ 4,6 en gain ×0,8, même rejet de la perturbation) |
| 13/11 | Article identifié (titre, auteurs) : pas d'observateur dans son résumé. **Observateur de perturbation ajouté** (extension du projet) : 5 variantes `inner_loop`, validées en simulation (le vrai nœud dans un harnais factice) |
| 13/11 | Campagne d'essais répétés préparée (`run_campagne.sh`, `analyse_campagne.py`), protocole des perturbations physiques |
| | **À faire** : étape 9 (campagne), étape 10 (perturbations physiques), puis rapport |

---

## 14. Références

- H. Xie, J. Zheng, R. Chai, H. T. Nguyen, « Robust tracking control of a differential drive wheeled mobile robot
  using fast nonsingular terminal sliding mode », *Computers & Electrical Engineering*, 96, 2021, 107488
  (article imposé). Son résumé annonce une structure interne/externe, une boucle interne FNTSM qui rejette les
  perturbations en temps fini, et ne mentionne pas d'observateur de perturbation (texte complet à relire).
- Y. Kanayama, Y. Kimura, F. Miyazaki, T. Noguchi, « A stable tracking control method for an autonomous mobile
  robot », *IEEE ICRA*, 1990 (loi de suivi de la boucle externe).
- Documentation TurtleBot3 (ROBOTIS), ROS 2 Humble.

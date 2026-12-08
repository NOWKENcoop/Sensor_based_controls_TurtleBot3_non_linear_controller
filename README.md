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
    ├── analyse_depart.py         ← essai à départ décalé : temps pour rejoindre la trajectoire, pic, effort de commande, perturbations ressenties (05/12) ; `--dossier` : série complète (08/12)
    ├── obs_hl.py                 ← estimateur de perturbation HORS LIGNE (réplique de l'observateur sur le log) : dater les poussées / rafales des essais sans observateur (08/12)
    ├── figures_presentation.py   ← figures FR + EN pour la présentation (écart au cours du temps, vue de dessus, départ décalé, synthèse, série) + CSV des données
    ├── diag_chocs.py             ← instants réels des chocs logiciels d'un log ; diag_bosse.py : compare nominal / chocs sur 0–5 s
    ├── DEMO_COMMANDES.md         ← fiche de commandes de la présentation (RViz, cercle, huit, poussées, souffleur, figures)
    ├── live_view.py              ← visualiseur : carte, trajectoire qui change de couleur, perturbation marquée, robot réel + jumeau au même instant
    ├── jumeau.py                 ← jumeau numérique : le vrai tracking_node sur le modèle identifié du robot (sans ROS)
    ├── rviz_suivi.py             ← RViz2 : le TurtleBot réel (sans lidar), trajectoire bleue définie au lancement du nœud, trace rouge dessinée derrière lui pendant qu'il roule ; départ à la touche Entrée (option)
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

Valeurs de la loi de Kanayama retenues : `kx = 1,7`, `ky = 30`, `kφ = 6` (gains d'origine). Pour des perturbations **répétées**, des gains externes plus forts, `ky = 100` et `kφ = 15`, ramènent le robot beaucoup plus vite sur la trajectoire (étape 9, « Le robot ne revient pas sur la trajectoire entre deux chocs »).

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

**Départ décalé (05/12).** Cette phase d'approche **efface** tout écart de départ : le robot rejoint d'abord le point de départ, puis le suivi commence
avec une erreur d'environ 3 cm au plus. Pour tester la **convergence** (le robot démarre à quelques centimètres de sa trajectoire et doit la rejoindre),
`start_dx`, `start_dy`, `start_dphi_deg` décalent le **début de la trajectoire** par rapport au robot, avec `anchor:=robot` ; le nœud passe alors en mode
`article` (suivi direct, sans approche) et le dit dans le terminal. Voir « Étape 10 bis ».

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
| 9 | **Campagne d'essais répétés** sur le robot : phase 1 faite (60 essais) ; ablation et choc court à faire | 🔄 |
| — | Outil : visualisation en temps réel et jumeau numérique (`live_view.py`) : à essayer avant les phases 2 et 3 | ✅ hors robot |
| 10 | **Perturbations physiques** et mesure au sol | ⬜ |
| 11 | Simulations de référence | ✅ |
| 12 | Sauvegarde git | à chaque étape |
| 13 | Rédaction du rapport | ⬜ |

### Programme des essais restants

| Phase | Quoi | Commande | Essais | Durée |
|---|---|---|---|---|
| 1 | ✅ **Faite** (13, 17 et 19/11) : campagne essentielle (4 cas × 3 configurations × 5 blocs) | `bash run_campagne.sh 5 campagne` | 60 | ≈ 1 h 10 |
| 2a | Ablation : que vaut chaque brique ? (3 cas × 5 configurations × 3 blocs) | `CASES="nominal biais_w gain_w" CONFIGS="sans ff fntsm dob fntsm_dob" bash run_campagne.sh 3 campagne_ablation` | 45 | ≈ 50 min |
| 2b | Choc court (1 cas × 4 configurations × 3 blocs) | `CASES="choc_w" CONFIGS="sans fntsm dob fntsm_dob" bash run_campagne.sh 3 campagne_choc` | 12 | ≈ 15 min |
| 2c | **Perturbations répétées** pendant le parcours (demande de l'encadrant : plusieurs fois, pas une seule) : 3 cas × 4 configurations × 3 blocs | `CASES="chocs_w rafales_w nominal" CONFIGS="sans fntsm dob fntsm_dob" bash run_campagne.sh 3 campagne_rafales` | 36 | ≈ 40 min |
| 2d | **Les mêmes sur le huit** (demande du 03/12 : pas seulement le cercle) : 2 huits de 62,8 s | `FORME=huit CASES="chocs_w rafales_w nominal" CONFIGS="sans fntsm dob fntsm_dob" bash run_campagne.sh 3 campagne_rafales_huit` | 36 | ≈ 47 min |
| 2e | **Chocs répétés plus forts**, visibles dans RViz (+0,6 puis +1,0 rad/s pendant 1 s, toutes les 4 s) : 2 cas × 4 configurations × 3 blocs, cercle puis huit | `CASES="chocs_moy chocs_fort" CONFIGS="sans fntsm dob fntsm_dob" bash run_campagne.sh 3 campagne_fort` ; huit : même commande avec `FORME=huit` et `campagne_fort_huit` | 24 + 24 | ≈ 25 min + 31 min |
| 2f | **Gains externes plus forts** (`KY=100 KPHI=15`) : le robot revient sur la trajectoire entre deux chocs ; mêmes cas, cercle puis huit. ✅ **Cercle et huit faits le 03/12** (`campagne_g100`, `campagne_g100_huit`) | `KY=100 KPHI=15 CASES="chocs_moy chocs_fort" CONFIGS="sans fntsm dob fntsm_dob" bash run_campagne.sh 3 campagne_g100` ; huit : ajouter `FORME=huit`, dossier `campagne_g100_huit` | 24 + 24 | ≈ 25 min + 31 min |
| 3 | Perturbations physiques : essai à blanc, charge ≈ 0,7 kg (le rapport de masse de l'article), charge 1,5 kg, tapis, seuil, **souffleur Makita à rafales répétées** (voir étape 10) | `SOL=1 CASES="…" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 3 campagne_…` | 1 + 5 × 9 | ≈ 1 h 20 |

Les essais isolés « biais de w avec filtres » et « répétition du gain angulaire » ne sont plus nécessaires : la
phase 1 les couvre avec répétitions.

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
≈ −0,064 avec (rad/s). Les perturbations sont bornées dans le nœud (biais w ±1,0 rad/s, biais v ±0,05 m/s,
gains entre 0,5 et 1,5 ; une valeur hors limites est ramenée à la limite **avec un avertissement** au lancement).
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

### Étape 9 : campagne d'essais répétés  🔄 (phase 1 faite)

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
chmod +x run_campagne.sh   # facultatif : si "Permission denied", lancer avec  bash run_campagne.sh
DRY=1 bash run_campagne.sh 1                 # 1. vérifier les commandes, sans robot
bash run_campagne.sh 5 campagne              # 2. campagne : 60 essais (pause entre blocs ; Ctrl+C = arrêt sûr)
python3 analyse_campagne.py campagne --fig ../../docs/figures/fig_campagne     # 3. statistiques et figures
```
- **Reprise** : relancer la même commande ; les essais déjà faits ne sont pas refaits.
- **Plus court** : `bash run_campagne.sh 3` (36 essais, ~40 min). Avec 3 répétitions l'intervalle de confiance est large
  (Student, 2 degrés de liberté : ± 4,3 écarts-types/√3).
- **Complète, avec ablation** (125 essais, ~2 h 10, à répartir sur plusieurs séances) :
  `CASES="nominal biais_w gain_w gain_v choc_w" CONFIGS="sans ff fntsm dob fntsm_dob" bash run_campagne.sh 5 campagne_complete`
- **Ne pas toucher** au robot ni au sol pendant un essai (du départ à l'arrêt du robot) : le 13/11, deux essais ont été perdus parce que le robot avait été soulevé ; garder la zone libre (0,6 m + 0,5 m de marge) ; batterie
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
- Les tableaux donnent aussi la **médiane**. L'analyse **signale** en tête les essais suspects (`/odom` figé, ou erreur
  > 2,5 × la médiane de ses répétitions) sans jamais les exclure d'office. `--exclure cas:config:bloc,…` les retire des
  tableaux et affiche l'effet de l'exclusion (avec / sans) ; la cause doit alors figurer dans le rapport.
  `resume_essais.csv` contient tous les essais (colonnes `gel` et `exclu`).
- **Chien de garde** : si `/odom` ne change plus pendant 1 s en phase TRACK, le nœud arrête le robot et sort avec le
  code 3 ; `run_campagne.sh` range alors le log dans `<dossier>/incidents/` et s'arrête (code 3). Deux échecs de suite :
  arrêt aussi (code 4). Reprise : relancer la même commande.

**Attendu** (simulation ; l'incertitude réelle sera **bien plus large** : la simulation n'a que le bruit de
mesure, sans dérive de batterie ni de sol). Déviation de vitesse, voir le tableau de l'étape 8 ; erreur corrigée
(40 ms) : sans 30 / FNTSM 15 / FNTSM + observateur 5 mm en gain angulaire.
**Critères de succès** : (i) FNTSM contre sans : l'IC de la déviation de vitesse exclut 0 en gain_w et gain_v ;
(ii) FNTSM + observateur contre FNTSM : amplitude de la déviation réduite de plus de 80 % (simulation : 97 à 99 %) ;
(iii) agitation de w du même ordre que celle du FNTSM filtré (≈ 0,006 à 0,008 rad/s par pas). **Si (ii) échoue sur le robot**, ce n'est pas un échec du
projet mais un résultat : le modèle du robot diffère de la simulation ; relever `dh_w` et l'écart de retard.

<!-- Après la campagne, décommenter : ![Résultats de la campagne](docs/figures/fig_campagne_erreur.png) -->
*(La figure `docs/figures/fig_campagne_erreur.png` est produite par l'analyse ; elle sera ajoutée ici après la campagne.)*

### Outil : visualisation en temps réel et jumeau numérique  ✅ (testé hors robot)

**But.** Voir **au même instant de suivi** le robot réel et son jumeau numérique sur une carte où la trajectoire
est **dessinée d'avance** et **change de couleur** quand le robot la parcourt, avec la perturbation marquée sur la
carte et sur la frise du temps. Trois usages : *décider* où et quand injecter la perturbation (avant l'essai), *vérifier*
en direct que le robot suit toujours la trajectoire au moment où elle s'applique, et *justifier* le résultat à la
soutenance (rejeu, image, GIF). Ces outils **n'ont aucune action sur la commande** : sans `viz:=true`, le nœud est
strictement celui des essais (logs identiques octet pour octet, vérifié sur le harnais factice).

**Ce qu'on lit à l'écran** (carte du haut, jumeau à gauche et robot réel à droite ; frise en bas)

| Élément | Signification |
|---|---|
| trait gris épais | trajectoire de référence, tracée avant le départ |
| tronçon vert → jaune → rouge | erreur de position **au moment du passage** du robot (échelle `--echelle`, 30 mm par défaut) ; il redevient gris à chaque tour |
| triangle | le robot, **orange** pendant la perturbation |
| cercle blanc | point de référence que le robot doit atteindre |
| triangle ▶ orange / carré ■ orange | où sur la trajectoire la perturbation **commence** / **finit** (un seul losange pour un choc de moins de 3 s) |
| bandeau « PERTURBATION ACTIVE » | rappel du type et de la valeur, pendant la fenêtre |
| frise du bas | erreur en fonction du temps, bande orange = fenêtre de perturbation, trait vertical = instant courant |

La couleur suit l'erreur **que voit le contrôleur** (pose `/odom` vieillie, voir §7) ; avec `--mesure ecart`, elle
suit la distance à la trajectoire (écart latéral), qui ne compte pas le retard le long du trajet.

**Le jumeau numérique n'est pas Gazebo.** `jumeau.py` exécute le **vrai** `tracking_node.py` (avec un `rclpy`
factice, sans ROS) sur le modèle du robot **identifié le 13/11** : retard pur et premier ordre par axe, troncature au
centième, plafond de roue, pose `/odom` vieillie de 40 ms (supposée), bruit de la vitesse. Il reproduit les essais
réels (tableau ci-dessous). Gazebo n'a ni ce retard, ni cette troncature, ni ce bruit : le jumeau est donc **plus proche
du robot réel** que la simulation Gazebo par défaut, et c'est ce qu'il faut dire dans le rapport. Le calcul prend
moins d'une seconde.

**Jumeau contre robot réel, phase 1** (erreur moyenne loggée en mm sur la fenêtre de mesure de chaque cas ; robot réel :
moyenne de 5 blocs ; jumeau : un calcul, bruit de pose 1 mm ; le modèle a été identifié le 13/11 sur des échelons,
**avant** la campagne, et n'a pas été réajusté dessus)

| Cas | sans (réel / jumeau) | FNTSM (réel / jumeau) | FNTSM + observateur (réel / jumeau) |
|---|---|---|---|
| nominal | 6,9 / 5,9 | 2,0 / 1,4 | 1,8 / 1,7 |
| biais_w | 8,2 / 8,6 | 8,1 / 7,7 | 2,0 / 1,6 |
| gain_w | 29,6 / 30,5 | 14,8 / 14,8 | 1,9 / 1,7 |
| gain_v | 17,5 / 17,0 | 13,0 / 12,3 | 2,0 / 1,7 |

L'écart est **au plus 1,0 mm** sur les 12 cases (le jumeau est un peu plus bas en nominal et avec l'observateur) ; la
déviation de vitesse du jumeau coïncide avec celle du robot à 0,001 près (gain_w : −0,106 / −0,062 / −0,001 m/s ou rad/s
contre −0,107 / −0,063 / −0,001). Ce tableau est la **preuve que l'écran du jumeau est représentatif** ; il
n'est valable que pour ces cas : sol, batterie et robot de la phase 1.

**Commandes** (depuis `~/projet_fntsm/src/tb3_fntsm/scripts`, après `source ~/projet_fntsm/env.sh`)

1. **Avant l'essai : où tombera la perturbation ?** (jumeau seul, aucun robot, aucun ROS)
   ```bash
   python3 live_view.py --previsu --campagne gain_w:fntsm_dob        # mêmes paramètres que run_campagne.sh
   python3 live_view.py --previsu --campagne biais_w:sans --vitesse 4  # lecture 4 fois plus rapide
   ```
   Les marques ▶ et ■ montrent la position de début et de fin sur le cercle ; on vérifie que le robot est bien
   établi sur la trajectoire (vert) **avant** le début de la perturbation.
2. **Pendant l'essai (temps réel)**. Terminal A (visualiseur), puis terminal B (nœud, mêmes arguments que d'habitude
   plus `viz:=true`) :
   ```bash
   # terminal A
   python3 live_view.py --reel --jumeau
   # terminal B : exactement la commande de l'essai, avec en plus  -p viz:=true
   python3 tracking_node.py --ros-args -p traj:=circle -p anchor:=robot -p radius:=0.3 -p v_ref:=0.12 -p ky:=30.0 \
       -p kphi:=6.0 -p rate:=20.0 -p duration:=47.1 -p quant_mode:=sd -p log_extra:=true \
       -p inner_loop:=fntsm_dob -p corr_tau:=0.2 -p dvd_tau:=0.3 -p dob_tau:=0.3 \
       -p pert_w_gain:=0.8 -p pert_t0:=10.0 -p pert_t1:=1000.0 -p log_path:=essai_viz.csv -p viz:=true
   ```
   Le visualiseur peut être lancé avant ou après le nœud, tant que celui-ci tourne (la configuration est
   conservée par le topic `/tracking/config`). Pendant l'approche, il affiche « approche … ». Marque d'un obstacle ou d'un tapis posé
   au sol, en coordonnées du repère du robot au départ : `--marque tapis:0.30,0.30`.
3. **Après l'essai : rejeu et justificatif**
   ```bash
   python3 live_view.py --rejouer campagne/gain_w__sans__01.csv --jumeau            # fenêtre ; Espace = pause
   python3 live_view.py --rejouer campagne/gain_w__sans__01.csv --jumeau --gif gain_w_sans.gif --vitesse 3
   python3 live_view.py --rejouer campagne/gain_w__fntsm_dob__01.csv --jumeau --png fig_gain_w_20s.png --instant 20
   ```
   `--png … --instant T` produit l'image fixe à l'instant T de suivi (pour le rapport) ; `--gif` ou `--mp4` (si
   `ffmpeg` est installé) produit l'animation pour les diapositives. Pour comparer **deux configurations côte à
   côte au même instant**, rejouer les deux logs et assembler les images à un même `--instant`.
4. **Dans RViz** : voir la section suivante (`rviz_suivi.py`).

**Paramètre du nœud** : `viz` (défaut `false`) ; avec `true`, le nœud publie la configuration (trajectoire, paramètres,
fenêtre de perturbation, pose de départ ; latched) sur `/tracking/config` et l'état à chaque pas sur `/tracking/state`
(deux `std_msgs/String` contenant du JSON : aucun message personnalisé à compiler).

**Ce qui a été vérifié, et ce qui ne l'a pas été.**
- Vérifié (hors robot, sur le harnais factice) : le nœud avec `viz:=false` produit des logs **identiques** à la
  version précédente (empreinte md5 identique sur trois configurations) ; avec `viz:=true`, le log et donc la commande
  envoyée sont **identiques** aussi, et le nœud publie 1 configuration et 942 états sur un essai de 47,1 s ; le jumeau
  reproduit les 12 cases de la phase 1 à 1 mm près (tableau ci-dessus) ; rejeu, images, GIF et fenêtre
  interactive (pause/reprise) testés sous écran virtuel avec Matplotlib 3.11 et PyQt5.
- **Non vérifié** : la fenêtre sur le PC du laboratoire (version de Matplotlib et du pilote graphique : le script
  essaie TkAgg, QtAgg, Qt5Agg, GTK3Agg), la découverte ROS entre le nœud et le visualiseur sur le robot réel,
  `viz:=true` sur le robot. Contrôles avant le premier essai :
  ```bash
  python3 -c "import matplotlib, sys; print(matplotlib.__version__)"
  python3 -c "import tkinter"                       # sinon : sudo apt install python3-tk (demander à l'encadrant)
  python3 live_view.py --previsu --campagne gain_w:fntsm_dob      # la fenêtre doit s'ouvrir sans robot
  ```
  Si aucune fenêtre ne s'ouvre, le rejeu en fichier fonctionne sans écran : `--png` et `--gif`.
- Le jumeau ne rend compte que de ce que le modèle sait faire : un robot **soulevé**, un patinage ou un tapis ne sont
  pas dans le modèle ; c'est précisément là que l'écart entre les deux panneaux est une information.

### Outil : le TurtleBot réel dans RViz (`rviz_suivi.py`)  ✅ testé hors RViz, ✅ essayé sur le robot le 03/12 (versions 3 et 4), 🔧 version 5 (traits encore plus fins, rafales) à confirmer

**But.** Pour la démonstration : dans **RViz2**, le **vrai TurtleBot3 Burger** (modèle 3D du paquet
`turtlebot3_description`, **sans le lidar**) est affiché **à la position du robot réel** ; la **trajectoire** est **dessinée en
bleu** dès le lancement du nœud de suivi, **avant** que le robot parte ; puis, **pendant que le robot se déplace**, une
**trace rouge** se dessine **derrière lui**, comme si un bac de peinture était accroché à l'arrière. Il n'y a **aucun robot
simulé** : tout ce qui bouge dans RViz est le robot réel, lu sur `/odom` (via `/tracking/state`).

| Élément dans RViz | Signification |
|---|---|
| **TurtleBot3 Burger gris foncé** | le robot réel. En temps réel : affichage **RobotModel** de RViz (modèle de `turtlebot3_description` publié par `rviz_suivi.py` **sans le lidar**, position donnée par la **TF du vrai robot** : les roues tournent comme les vraies). En répétition sans robot (`--previsu`, `--rejouer`) : mêmes maillages dessinés par des marqueurs, à la pose simulée |
| **bande bleue fine** (18 mm), halo clair, pointillés clairs au centre, 11 chevrons « > » de sens de parcours | la trajectoire de référence, dessinée à la réception de `/tracking/config`, donc dès que le nœud est prêt, avant le départ |
| **trace rouge fine** (7 mm, liseré rouge sombre de 1,5 mm de chaque côté, plus claire sur les 100 derniers points : peinture fraîche) | là où le robot **est passé** : un point tous les 3 mm de déplacement, **rien tant que le robot ne bouge pas**, jamais en avance sur lui. Plus étroite que la bande bleue, elle se dessine **dans** la bande : on voit l'écart de suivi (la trace sort de la bande quand l'erreur dépasse 9 mm) ; les pointillés disparaissent là où le robot est passé. Pour qu'elle recouvre la bande : `--largeur-trace 0.02` |
| fine ligne jaune (8 mm) sur un sol clair | l'arène (côté 1,6 m ; le huit de 0,74 m y tient aussi ; `--arene 2.4` seulement pour le grand huit `a` = 0,7 m, réglage par défaut du nœud) |
| damier noir et blanc, mât noir fin portant « depart/arrivee » au-dessus du robot | début et fin de la trajectoire, en travers de la bande ; le robot arrêté sur la ligne ne cache pas l'étiquette |
| ~~poteau orange à boule / cube~~ (supprimé le 05/12) | plus aucun marqueur de perturbation n'est dessiné d'avance |
| **pastille orange** (petite boule posée au sol, Ø 22 mm) | **depuis le 05/12** : posée à l'endroit où le robot **a ressenti** une perturbation (estimation de l'observateur au-dessus du seuil), au moment où il l'a ressentie ; jamais d'avance, jamais selon l'horaire ; 60 au plus ; effacées à chaque nouvel essai |
| ~~arc orange translucide~~ (supprimé le 05/12) | |
| anneau orange fin (Ø 32 cm) et disque très léger autour du robot, ligne `PERTURBATION_RESSENTIE` | le robot **ressent** une perturbation en ce moment (observateur) ; avec `--signal-souffleur` : horaire du souffleur (aide, `SOUFFLER_MAINTENANT`) |
| titre et ligne d'état **sur le sol de l'arène**, de part et d'autre du parcours | titre de l'essai (configuration, perturbation) ; ligne d'état : `tour_2/3\|t=19,9s\|erreur_0,6mm` (`huit_1/2` pour le huit), avec pendant une perturbation une 2e ligne `PERTURBATION:_gain_angulaire_x0,8` ; en vert `TERMINE\|erreur_moyenne_…mm\|max_…mm` à la fin de l'essai, ou `ARRETE\|essai_interrompu_a_t=…s` si le nœud s'arrête avant la fin (Ctrl+C) ; avec `pert_cue:=true` (souffleur à la main), la 2e ligne devient `SOUFFLER_MAINTENANT` pendant chaque rafale. Les textes sont écrits **en ASCII, sans espace** (`_` à la place, ponctuation collée) : sur ce PC, RViz laisse un trou de plusieurs lettres à la place d'une espace et n'affiche ni le point médian ni les accents (captures du 03/12) |
| dalle orange | repère posé au sol : `--marque tapis:0.30,0.30` (repère du robot au départ) |

**Comment ça marche.**
- Le nœud réel est lancé avec `-p viz:=true` : il publie sa configuration (trajectoire d'une période, paramètres, fenêtre de
  perturbation ; conservée par `/tracking/config`) puis son état à chaque pas (`/tracking/state`). `rviz_suivi.py` ne fait que
  **lire** ces deux topics et publier des marqueurs sur `/suivi/markers`.
- Le repère de RViz (`map`) est celui de la scène : origine au centre du parcours, axe x selon le cap de départ du robot.
  `rviz_suivi.py` publie la transformation fixe `map → odom` sur `/tf_static` pour que l'odométrie du vrai robot s'y place
  correctement ; avant l'arrivée de la configuration du nœud, il publie l'identité, pour que le repère `map` existe et que
  RViz n'affiche pas d'erreur rouge pendant l'attente.
- **Le TurtleBot** : en temps réel, c'est l'affichage standard **RobotModel** de RViz. Le robot (`turtlebot3_bringup`) publie
  déjà la TF `odom → base_footprint` et les articulations des roues ; `rviz_suivi.py` lit l'URDF installé
  (`turtlebot3_description/urdf/turtlebot3_burger.urdf`), **retire la forme visible du lien du lidar** (`base_scan`, lien
  conservé pour la TF) et publie cette description sur `/suivi/robot_description`, que RobotModel affiche. **Particularité de
  cet URDF** (vue avec `--diag-modele` sur le PC) : les noms de liens y sont écrits `${namespace}base_link`, `${namespace}base_scan`…, un
  modèle que `turtlebot3_bringup` complète au lancement (préfixe vide par défaut) ; le script fait la même substitution. Si l'URDF local
  est introuvable, RobotModel retombe sur le `/robot_description` du robot : le lidar est alors visible (le décocher :
  RobotModel ▸ Links ▸ `base_scan`) et le script le dit. En répétition sans robot, il n'y a pas de TF réelle : le robot est
  alors dessiné par des marqueurs (maillages de l'URDF, lidar exclu) ; `--marqueurs` force ce mode en temps réel, et si
  l'URDF ou un maillage manque, il se rabat sur des formes simples **en en écrivant la raison**. `--diag-modele` montre ce qui est
  lu (emplacements essayés, liens, joints, maillages).
- La trace est décidée **à chaque message d'état** (position mesurée du robot), jamais à l'avance. Pendant l'approche du
  départ (états ALIGN, TURN, DRIVE), le robot roule déjà : la trace commence donc à ce moment, et la ligne d'état
  affiche « approche du départ ».
- Chaque nouveau lancement du nœud (nouvelle configuration) efface la trace et redessine la trajectoire.
- **Fin d'essai.** Quand le nœud atteint sa `duration`, il coupe la commande et s'arrête (le robot ralentit d'environ 1,5 à 2 cm,
  voir §11) ; `rviz_suivi.py` affiche alors `TERMINE` avec l'erreur moyenne et maximale de l'essai, et garde la trace complète. Si
  les états s'arrêtent avant (Ctrl+C), il affiche `ARRETE`. **Un seul tour** (arrêt sur le damier de départ, trajectoire peinte
  une fois) : `-p duration:=15.7` pour le cercle R = 0,3 m à 0,12 m/s (période 15,7 s) ; la campagne d'essais garde 47,1 s (3 tours).

**Sécurité.** `rviz_suivi.py` **ne commande rien** : il ne publie ni `/cmd_vel` ni aucune vitesse. Il publie seulement
`/suivi/markers`, `/tf_static` et, **uniquement avec `--depart`**, un message vide `/tracking/go`. Il n'y a aucun robot
simulé qui puisse toucher au vrai robot.

**Marche à suivre** (chaque terminal : `source ~/projet_fntsm/env.sh`, puis `cd ~/projet_fntsm/src/tb3_fntsm/scripts`)
1. **Contrôles avant le premier essai** (une fois) :
   ```bash
   which rviz2                                    # doit afficher un chemin ; sinon : sudo apt install ros-humble-rviz2
   ls $(ros2 pkg prefix turtlebot3_description)/share/turtlebot3_description/urdf/turtlebot3_burger.urdf
   ls $(ros2 pkg prefix turtlebot3_description)/share/turtlebot3_description/meshes/*
   python3 rviz_suivi.py --diag-modele            # d'où vient le modèle du TurtleBot (sans ROS, sans RViz) ; à envoyer si le robot est « lambda »
   ```
2. **Répétition sans robot** (jumeau numérique à la place du robot réel) :
   ```bash
   python3 rviz_suivi.py --previsu --campagne gain_w:fntsm_dob
   python3 rviz_suivi.py --previsu --campagne chocs_w:fntsm_dob:huit        # le huit (2 huits, 15 rafales)
   ```
   RViz2 s'ouvre ; la trajectoire bleue et le robot apparaissent, puis (après 1 s) le robot roule et laisse sa trace rouge.
   Ctrl+C pour quitter (RViz se ferme avec le script). `--vitesse 3` accélère, `--boucle` recommence.
3. **Essai réel** (le robot est lancé : `ros2 launch turtlebot3_bringup robot.launch.py`, qui fournit la TF et le modèle du TurtleBot).
   - Terminal 1 : `python3 rviz_suivi.py` (ouvre RViz2 et attend le nœud).
   - Terminal 2 : **exactement la commande habituelle du nœud, plus `-p viz:=true`** (voir l'étape 9 ; par exemple
     `python3 tracking_node.py --ros-args -p traj:=circle -p anchor:=robot -p radius:=0.3 -p v_ref:=0.12 -p ky:=30.0 -p kphi:=6.0 -p rate:=20.0 -p duration:=47.1 -p quant_mode:=sd -p log_extra:=true -p inner_loop:=fntsm_dob -p corr_tau:=0.2 -p dvd_tau:=0.3 -p dob_tau:=0.3 -p pert_w_gain:=0.8 -p pert_t0:=10.0 -p pert_t1:=1000.0 -p log_path:=essai1.csv -p viz:=true`).
   - Dans RViz, la trajectoire bleue et le robot apparaissent dès que le nœud est lancé ; le robot part, la trace rouge se
     dessine derrière lui. Le visualiseur peut être lancé avant ou après le nœud.
4. **Départ à la touche Entrée** (pour une présentation : on règle la caméra de RViz, puis on part) :
   - Terminal 1 : `python3 rviz_suivi.py --depart`
   - Terminal 2 : la commande du nœud avec **`-p viz:=true -p wait_go:=true`** : le robot reste immobile.
   - Terminal 1 : quand le cadre **PRET** s'affiche, **une main sur le Ctrl+C du terminal 2**, puis **Entrée** : un seul message
     `/tracking/go` part. Le départ est refusé (« DEPART REFUSE ») si personne ne l'écoute : le nœud n'a pas
     `wait_go:=true`, ou le domaine n'est pas le bon.
5. **Rejeu d'un log** (après l'essai) : `python3 rviz_suivi.py --rejouer essai1.csv --campagne gain_w:fntsm_dob`
   (`--campagne cas:config` donne les paramètres si le nom du log n'est pas de la forme `cas__config__bloc.csv` ; ajouter `:huit` pour un log du huit : `--campagne chocs_w:fntsm_dob:huit`).
6. **RViz déjà ouvert** : `--sans-rviz` n'ouvre pas RViz ; ouvrir à la main `rviz2 -d suivi.rviz` (le fichier est réécrit à
   chaque lancement ; `--ecrire-config FICHIER` écrit seulement la configuration).
7. **Vérifier la liaison** (autre terminal) : `ros2 topic list` doit montrer `/tracking/config`, `/tracking/state`,
   `/suivi/markers` ; `ros2 topic info /suivi/markers` doit montrer 1 publieur et 1 abonné (RViz) ; `ros2 topic info /cmd_vel`
   ne doit lister **aucun** nœud `rviz_suivi`.

Options : `--arene` (côté de l'arène jaune, m), `--vue incline|haut` (caméra de départ), `--largeur` (bande bleue, 0,018 m),
`--largeur-trace` (trace, 0,007 m ; plus large que la bande, elle la recouvre), `--marque nom:x,y`, `--vitesse`, `--boucle`, `--avec-lidar`, `--pose0` (prévisualisation),
`--marqueurs` (robot par marqueurs au lieu de RobotModel), `--urdf FICHIER`, `--diag-modele`, `--espace` (caractère ASCII remplaçant les
espaces des textes, `_` par défaut ; `--espace " "` les garde), `--taille-texte 1.5`, `--texte-accents` (garde les accents ; par défaut les textes sont en ASCII pur).
Dans RViz, le panneau de gauche permet de masquer les éléments (les espaces de noms de « Suivi » se décochent un à un).

**Ce qui est vérifié, et ce qui ne l'est pas.**
- *Hors RViz* (faux ROS, **messages réels enregistrés** du nœud : 1 configuration, 942 états) : la trajectoire bleue
  (361 points) est publiée **avant** tout état et la trace est **absente** tant que le robot n'a pas bougé (bruit
  d'odométrie de 0,5 mm sans effet) ; un point de trace tous les ≥ 3 mm, dernière extrémité = robot (via `map → odom`,
  0,00 mm), trace à moins de 5 mm de la trajectoire bleue ; trace qui démarre pendant l'approche (états sans erreur) ;
  poteaux, arc, disque et textes de perturbation (gain permanent, biais borné, choc court) ; `--depart` ; rejeu d'un log
  réel et prévisualisation par le jumeau ; configuration RViz en YAML valide ; description du robot sans lidar (le lien
  `base_scan` reste, sans forme) ; lecture de l'URDF avec joint écrit à l'envers ou `xmlns` par défaut ; raison de chaque
  repli écrite ; aucun éditeur sur `/cmd_vel`.
- *Diagnostic sur le PC, 03/12 (`--diag-modele`)* : URDF trouvé dans `~/turtlebot3_ws/install/turtlebot3_description/…`, 7 liens
  nommés `${namespace}…`, quatre maillages (`burger_base`, `left_tire`, `right_tire`, `lds`) ; version 2 : « 0 element retire » car le lien
  s'appelait `${namespace}base_scan`. Corrigé (le lidar est aussi reconnu à son maillage `lds.stl`) et testé sur un URDF de même forme.
- *Premier essai sur le PC, 03/12* : RViz s'ouvre ; arène jaune, cercle bleu, flèche verte et textes s'affichent ; le
  TurtleBot réel (RobotModel coché à la main) se place au départ du cercle, ce qui confirme la transformation `map → odom` ;
  le signal `/tracking/go` envoyé par `rviz_suivi.py --depart` a bien été reçu par le nœud réel, qui a suivi pendant environ
  45 s (arrêt manuel avant la fin des 47,1 s : log tronqué). **Problèmes vus** : (1) le lidar apparaissait avec RobotModel
  (le réglage `base_scan` écrit dans le fichier de configuration ne l'a pas masqué ; cause non observée) ; (2) la première version affichait « formes
  simples (URDF … introuvable) » alors que l'URDF existe : la cause exacte n'a pas été observée ; la lecture de l'URDF a été
  rendue indépendante de l'ordre des joints et des espaces de noms, et le message dit maintenant la vraie raison ; (3) les textes
  avaient des espaces d'environ 1 m (remplacées par `·`). Ces trois corrections sont testées hors RViz seulement.
- *Essais d'un tour sur le robot réel, 03/12 (version 3 ; `duration:=15.7`, sans perturbation, puis `fntsm_dob` avec gain angulaire ×0,8 dès 5 s)*.
  **Vu sur vos captures** : le lidar ne se distingue plus sur le robot (le terminal annonce « lidar retire (2 element(s)) ») ; la trace rouge se dessine derrière le
  robot et s'arrête au robot, le reste de la bande reste bleu ; le modèle du robot avance avec la tête de la trace ; pendant la perturbation, le poteau
  orange, le disque orange et le texte « PERTURBATION : gain angulaire ×0,8 » s'affichent ; à la fin du tour le nœud s'arrête de lui-même et RViz affiche
  `TERMINE` (valeurs affichées : « erreur moyenne 8,5 mm, max 19,7 mm » sans boucle interne ; « 2,5 mm, max 23,7 mm » avec FNTSM + observateur : un seul
  tour chacun, calculés par l'affichage, **à ne pas citer comme mesures de campagne**) ; le robot est resté sur le damier. **Défauts vus** : traits trop
  épais (trace de 30 mm qui recouvre presque toute la bande bleue, arène de 40 mm, flèches pleines) ; mots des textes toujours séparés de plusieurs
  lettres, le point médian n'apparaissant pas, et textes coupés au bord de la vue ; étiquette « depart / arrivee » cachée par le robot arrêté sur la
  ligne. **Corrigé dans la version 4** : bande 26 mm, trace 10 mm dans la bande, arène 12 mm, chevrons fins, damier réduit, étiquette sur un mât au-dessus du
  robot, anneau orange, textes en ASCII sans espace placés sur le sol de l'arène (testé hors RViz, rendu de contrôle vu de dessus).
- *Version 4 sur le PC, 03/12 à 13 h 21 (un tour sans perturbation, `TERMINE\|erreur_moyenne_8,3mm\|max_21,0mm`)*. **Vu sur la capture** : les textes en `_` sont lisibles
  (mots à largeur normale : l'hypothèse sur la police de RViz est confirmée) ; titre et ligne d'état sont sur le sol de l'arène ; la bande bleue avec la trace
  rouge dedans, les chevrons et l'arène sont nets ; le robot est arrêté sur le damier. **Défauts vus / demandes** : traits encore à affiner (« réduit encore
  l'épaisseur des traits ») ; étiquette « depart/arrivee » en partie cachée par le robot. **Version 5** : bande 18 mm, trace 7 mm (liseré 1,5 mm), arène 8 mm,
  pointillés 2 mm, chevrons 3 mm, damier de 12 mm, poteaux de 8 mm, étiquette de départ plus haute (0,31 m) ; **rafales** de perturbation (pions orange,
  voir l'étape 9) ; testé hors RViz.
- **Non vérifié** : le rendu de la version 5 dans RViz2 (traits à 18, 7 et 8 mm, pions et taches des rafales, anneau, transparence de l'arc et du disque) ;
  que RViz affiche le retour à la ligne (2e ligne de l'état pendant une perturbation, 2e ligne du titre et du poteau en rafales) ; la simultanéité robot réel /
  affichage (décalage attendu : un pas de commande + l'âge de la pose `/odom` ; non rapportée) ; les maillages en mode `--marqueurs` ; la vue de départ de la caméra.

**Perturbations répétées pendant le parcours (demande de l'encadrant, 03/12).** L'encadrant demande que les
perturbations ne soient **pas appliquées une seule fois**, mais **plusieurs fois au cours d'un parcours**. Le nœud sait
maintenant les répéter : `pert_period` (s) et `pert_on` (s) découpent la fenêtre [`pert_t0`, `pert_t1`) en **rafales** : la
perturbation agit pendant `pert_on` secondes à `pert_t0`, `pert_t0 + pert_period`, `pert_t0 + 2 pert_period`, … Par défaut
(`pert_period` = 0) rien ne change : **logs identiques à l'ancienne version** (empreinte md5) sur 4 essais, dont un choc court et
un gain permanent.

| Cas | Perturbation (sur la commande de w) | Rafales sur 47,1 s |
|---|---|---|
| `chocs_w` | +0,3 rad/s pendant 0,4 s, toutes les 4 s dès 5 s (comme `choc_w`, mais répété) | 11 |
| `rafales_w` | +0,1 rad/s pendant 1,5 s, toutes les 5 s dès 5 s (rafales longues, plus proches d'un souffleur) | 9 |

```bash
CASES="chocs_w rafales_w nominal" CONFIGS="sans fntsm dob fntsm_dob" bash run_campagne.sh 3 campagne_rafales   # 36 essais, ≈ 40 min
python3 analyse_campagne.py campagne_rafales --fig campagne_rafales/fig
python3 rviz_suivi.py --previsu --campagne chocs_w:fntsm_dob      # répétition dans RViz, sans robot : un pion orange par rafale
```
- Les périodes (4 s, 5 s) ne divisent pas le tour de 15,7 s, mais 4 s vaut presque un **quart de tour** (3,93 s) : sur le cercle, les chocs
  tombent surtout en **4 endroits** (RViz : 4 groupes de 3 pions), ce qui est sans importance puisque la courbure est partout la même. Sur le huit
  (31,4 s = 7,85 périodes), les chocs sont répartis sur tout le parcours, courbures et sens de rotation compris. Sous des chocs forts, la trace du
  cercle sans boucle interne prend la forme d'un **carré aux coins arrondis** (4 chocs par tour, aux mêmes endroits).
- L'analyse mesure l'**erreur** de 5 s à la fin et l'**effet** (déviation de vitesse) **dans les rafales seulement** ; l'observateur
  est comparé au biais injecté. Ne comparer que les configurations **d'un même cas** : les fenêtres de mesure diffèrent
  (2 s pour `nominal`, 5 s pour les cas répétés).
- Vérifié hors robot : 11 rafales de 0,4 s exactement (88 pas de commande), `w_sent − w_cmd` = +0,305 rad/s dans les rafales
  et ≈ 0 en dehors ; validation des paramètres ; `analyse_campagne.py` sur 36 essais produits par le jumeau.
- **Simulation (jumeau, 3 tirages ; erreur loggée moyenne en mm ; pas des mesures du robot)** : `chocs_w` : sans boucle 3,3 /
  FNTSM 4,6 / observateur seul 2,2 / FNTSM + observateur 1,9 ; `rafales_w` : 4,0 / 4,5 / 2,4 / 2,0. À confirmer sur le robot :
  sous des perturbations répétées le FNTSM seul ferait **moins bien que sans boucle interne** (cause non étudiée), et
  l'observateur corrigerait.

**Le même essai sur le huit (demande du 03/12 : tester aussi le huit, pas seulement le cercle).** `FORME=huit` remplace le cercle par
le huit de l'étape 7 (`a` = 0,4 m, `W` = 0,2 rad/s ; 31,4 s par huit) sur **2 huits = 62,8 s** : le robot revient à son point de départ,
comme avec 3 tours de cercle. Les cas, les configurations et l'analyse sont les mêmes ; seules la trajectoire et la durée changent.
```bash
FORME=huit CASES="chocs_w rafales_w nominal" CONFIGS="sans fntsm dob fntsm_dob" bash run_campagne.sh 3 campagne_rafales_huit   # 36 essais, ≈ 47 min
python3 analyse_campagne.py campagne_rafales_huit --fig campagne_rafales_huit/fig
python3 rviz_suivi.py --previsu --campagne chocs_w:fntsm_dob:huit      # huit dans RViz, sans robot
```
- **Place** : zone libre de 1,2 m × 1,2 m ; le point de départ est le **croisement du huit**, au centre d'un carré de 0,74 m de côté :
  poser le robot au centre de la zone, quel que soit son cap.
- **Un dossier = une forme** : le script écrit `forme.txt` dans le dossier et **refuse** de mélanger cercle et huit (`FORME=huit` avec
  un dossier de cercle : arrêt immédiat) ; `analyse_campagne.py` affiche la forme lue.
- Sur 62,8 s, les rafales sont plus nombreuses : **15** chocs de 0,4 s (`chocs_w`), **12** rafales de 1,5 s (`rafales_w`), **15** rafales de
  1 s signalées (`souffle_rafales`, étape 10). Le huit passe par des courbures et des sens de rotation différents : une même rafale
  de w n'a pas le même effet à chaque endroit.
- RViz : `--campagne cas:config:huit` (prévisualisation et rejeu) ; le compteur affiche `huit_1/2`, `huit_2/2` ; l'arène de 1,6 m convient.
  Avec le nœud réel, rien à préciser : RViz lit le huit dans la configuration publiée par le nœud.
- **Simulation (jumeau, 3 tirages ; erreur loggée moyenne en mm ; pas des mesures du robot)**, sans boucle / FNTSM / observateur seul /
  FNTSM + observateur : nominal 8,8 / 2,3 / 3,6 / 2,6 ; `chocs_w` 11,9 / 6,6 / 3,8 / 2,7 ; `rafales_w` 12,1 / 6,5 / 3,8 / 2,7. Le nominal sans boucle
  (8,8 mm) est proche de la mesure du robot (8,1 mm, étape 7). **À confirmer sur le robot** : sur le huit, contrairement au cercle,
  le FNTSM seul améliorerait déjà l'erreur sous rafales, et l'observateur l'améliorerait encore ; l'observateur n'a **jamais été essayé
  sur le huit réel**.

**Chocs plus forts, visibles dans RViz (constat du 03/12).** Le premier essai réel des rafales (+0,3 rad/s pendant 0,4 s) a été jugé **trop
léger** : dans RViz, la trace rouge reste dans la bande bleue de 18 mm, on ne voit pas la perturbation (erreur moyenne 3,8 mm, pic
23,6 mm sur le cercle ; 2,5 mm et 22,2 mm sur le huit, avec FNTSM + observateur). Deux raisons :
- un choc de +0,3 rad/s pendant 0,4 s ne tourne le robot que de **0,12 rad (7°)**, et la loi de suivi (`ky` = 30, `kphi` = 6) le corrige vite (jumeau : écart
  maximal de 9 mm sans boucle interne, 5 mm avec FNTSM + observateur) ;
- RViz ne montre que l'**écart latéral** (la trace comparée à la ligne bleue). Un biais sur **v** décale le robot **le long** de la
  trajectoire et ne se voit pas : pour une démonstration visible, la perturbation doit porter sur **w**.

La limite du nœud sur `pert_w_bias` passe donc de ±0,3 à **±1,0 rad/s** (le robot sait tourner à 2,84 rad/s ; la saturation des roues à 0,20 m/s
reste en place, elle ramène +1,0 rad/s à ≈ +0,96 rad/s en pratique). Deux cas s'ajoutent, des chocs de **1 s** toutes les 4 s dès 5 s :

| Cas | Choc sur w | Chocs sur le cercle (47,1 s) | Chocs sur le huit (62,8 s) |
|---|---|---|---|
| `chocs_w` | +0,3 rad/s pendant 0,4 s | 11 | 15 |
| `chocs_moy` | **+0,6 rad/s pendant 1 s** | 11 | 15 |
| `chocs_fort` | **+1,0 rad/s pendant 1 s** | 11 | 15 |

```bash
CASES="chocs_moy chocs_fort" CONFIGS="sans fntsm dob fntsm_dob" bash run_campagne.sh 3 campagne_fort                    # cercle, 24 essais, ≈ 25 min
FORME=huit CASES="chocs_moy chocs_fort" CONFIGS="sans fntsm dob fntsm_dob" bash run_campagne.sh 3 campagne_fort_huit    # huit, 24 essais, ≈ 31 min
python3 rviz_suivi.py --previsu --campagne chocs_fort:sans             # voir l'écart dans RViz sans robot ; essayer aussi chocs_fort:fntsm_dob et :huit
```
**Simulation (jumeau, 3 tirages ; erreur loggée moyenne en mm, sans boucle / FNTSM / observateur seul / FNTSM + observateur ; pas des mesures du robot)** :

| | `chocs_w` | `chocs_moy` | `chocs_fort` |
|---|---|---|---|
| Cercle | 3,3 / 4,6 / 2,2 / 1,9 | 31,9 / 22,8 / 12,7 / 8,3 | 53,3 / 41,5 / 32,2 / 22,3 |
| Huit | 11,9 / 6,6 / 3,8 / 2,7 | 51,2 / 32,3 / 17,3 / 11,3 | 80,4 / 58,5 / 45,9 / 32,6 |

**Écart maximal de la trace à la trajectoire** (jumeau, `chocs_fort`) : cercle ≈ **86 mm sans boucle**, ≈ 39 mm avec FNTSM + observateur ;
huit ≈ **114 mm** sans boucle, ≈ 53 mm avec. Soit 5 à 6 fois la largeur de la bande bleue : visible. **Pour la démonstration**, lancer le **même**
choc fort avec `inner_loop:=none` puis `inner_loop:=fntsm_dob` : la trace rouge s'écarte de la ligne bleue dans le premier cas et la suit de plus près
dans le second.
- **Prudence** : le jumeau **sous-estime** les erreurs du robot réel (cercle `chocs_w`, FNTSM + observateur : 1,9 mm simulés, 3,8 mm mesurés, pic de 23,6 mm).
  Commencer par `chocs_moy`, une main sur le Ctrl+C, puis `chocs_fort`. Zone libre de 1,2 m × 1,2 m minimum (huit : l'écart de 11 cm sans boucle
  laisse 12 cm de marge de chaque côté), rien d'autre dans la zone.
- Une valeur de `pert_w_bias` hors des limites est ramenée à la limite : le nœud l'écrit (`pert_w_bias = 1.5 hors des limites : ramene a 1.0`), il ne tronque plus en silence.
- Le souffleur (étape 10) est une **force** : sa puissance n'a rien à voir avec ces biais, qui ne servent qu'à une perturbation logicielle visible et
  répétable ; l'intensité du souffleur se règle à la distance et se mesure à part (anémomètre ou peson, étape 10).

**Le robot ne revient pas sur la trajectoire entre deux chocs (constat du 03/12, remarque de l'encadrant).** Premiers essais réels des chocs forts
(1 essai chacun, erreur loggée moyenne / pic en mm ; entre parenthèses la moyenne du jumeau) :

| Essai | Sans boucle interne | FNTSM + observateur |
|---|---|---|
| Cercle, `chocs_moy` (+0,6 rad/s, 1 s) | 27,5 / 47,2 (jumeau 31,9) | non fait |
| Cercle, `chocs_fort` (+1,0 rad/s, 1 s) | 44,4 / 71,3 (53,3) | **21,0 / 37,5** (22,3) |
| Huit, `chocs_fort` | 76,1 / 136,4 (80,4) | **37,1 / 66,5** (32,6) |

Deux constats. (1) Le jumeau prévoit les erreurs moyennes à 6 à 20 % près, et la boucle interne **divise l'erreur par 2** (2,1 sur le cercle,
2,05 sur le huit ; le jumeau prévoyait 2,4 et 2,5). (2) **Mais la trace rouge ne revient pas sur la ligne bleue entre deux chocs**, même avec FNTSM + observateur : l'encadrant attend que le
robot « retrouve sa trajectoire » après **chaque** perturbation, et ce n'est pas le cas.

**Cause.** Ce n'est pas la boucle interne : elle corrige le suivi de **vitesse**. Le retour sur la trajectoire est le travail de la boucle **externe**
(Kanayama), qui est lente à 0,12 m/s : l'écart latéral obéit à `ÿe = −v²·ky·ye − v·kφ·ẏe`, donc une pulsation `ωn = v·√ky` et un amortissement
`ζ = v·kφ / (2·ωn)`. Avec `ky` = 30 et `kφ` = 6 : `ωn` = 0,66 rad/s, `ζ` = 0,55, l'écart décroît comme `e^(−0,36·t)` : constante de temps **2,8 s**, il ne
retombe qu'à 34 % en 3 s, soit le temps entre la fin d'un choc et le suivant. Le jumeau le confirme : 0,5 s avant le choc suivant, la trace est encore à **45 mm**
de la ligne sans boucle interne (13 mm avec FNTSM + observateur) ; elle ne repasse **pratiquement jamais** sous 10 mm avant le choc suivant. La vitesse ne peut pas augmenter beaucoup
(saturation des roues, §5) : le levier est le **gain externe**.

**Remède : `ky` et `kφ` plus forts** (à 100 / 15 : `ωn` = 1,2 rad/s, `ζ` = 0,75, constante de temps 1,1 s ; à 150 / 20 : 0,8 s). Jumeau, `chocs_fort`, 3 tirages ; écart de la trace à la trajectoire : maximal, 0,5 s avant le choc suivant, nombre de chocs après lesquels l'écart **repasse sous 10 mm et y reste** jusqu'au choc suivant, et temps de retour
depuis la fin du choc (« 3 à 6 sur 10 » : le résultat dépend du tirage de bruit, l'écart avant le choc suivant étant proche du seuil) :

| | Gains `ky` / `kφ` | Écart max (mm) | Avant le choc suivant (mm) | Chocs revenus | Retour (s, sur les revenus) |
|---|---|---|---|---|---|
| Cercle, sans boucle | 30 / 6 (origine) | 85 | 45 | 0 sur 10 | jamais |
| | **100 / 15** | 45 | 2,2 | 10 sur 10 | 1,9 |
| | 150 / 20 | 37 | 1,9 | 10 sur 10 | 1,4 |
| Cercle, FNTSM + observateur | 30 / 6 | 38 | 13 | 3 à 6 sur 10 | 2,9 |
| | **100 / 15** | 23 | 1,1 | 10 sur 10 | 1,1 |
| | 150 / 20 | 19 | 1,0 | 10 sur 10 | 0,7 |
| Huit, sans boucle | 30 / 6 | 114 | 73 | 0 sur 14 | jamais |
| | **100 / 15** | 50 | 15 | 3 sur 14 | 2,2 |
| | 150 / 20 | 39 | 7,1 | 12 sur 14 | 2,3 |
| Huit, FNTSM + observateur | 30 / 6 | 52 | 27 | 0 sur 14 | jamais |
| | **100 / 15** | 25 | 4,6 | 14 sur 14 | 2,0 |
| | 150 / 20 | 20 | 2,0 | 14 sur 14 | 1,2 |

Erreur loggée moyenne du jumeau (mm ; sans boucle / FNTSM / observateur seul / FNTSM + observateur ; 3 tirages), gains 100 / 15 contre 30 / 6 :

| | `chocs_moy` | `chocs_fort` |
|---|---|---|
| Cercle, 30 / 6 | 31,9 / 22,8 / 12,7 / 8,3 | 53,3 / 41,5 / 32,2 / 22,3 |
| Cercle, **100 / 15** | 11,6 / 7,6 / 5,6 / 3,8 | 19,2 / 14,0 / 11,5 / 8,2 |
| Huit, 30 / 6 | 51,2 / 32,3 / 17,3 / 11,3 | 80,4 / 58,5 / 45,9 / 32,6 |
| Huit, **100 / 15** | 16,8 / 10,6 / 6,3 / 4,3 | 26,6 / 19,7 / 15,2 / 11,0 |

- **Pourquoi 100 / 15 et pas plus** : plus de gain, c'est plus de réactivité mais aussi plus d'agitation de la commande (variation de w par pas, FNTSM +
  observateur, cercle, `chocs_fort` : 0,026 à 30 / 6, 0,047 à 100 / 15, 0,061 à 150 / 20) et moins de marge sur les retards. Jumeau avec un retard
  **supplémentaire de 100 ms** sur les deux axes et une pose vieillie de 80 ms (plante mal identifiée) : 100 / 15 reste stable (nominal, 1,3 mm), 150 / 20
  commence à osciller sur le cercle (2,9 mm, agitation ×5) et 300 / 30 devient agité dès +50 ms (agitation doublée). **Essayer 100 / 15 d'abord** ; 150 / 20 seulement si le robot réel
  est sans oscillation à 100 / 15. Le nominal s'améliore aussi (cercle sans boucle, erreur loggée : 5,9 → 2,1 mm).
- **Ce qui change dans le rapport** : les résultats des étapes 3 à 8 et des campagnes à 30 / 6 restent valables comme **gains d'origine**. Les résultats à 100 / 15 sont une
  **série à part** : ne comparer les configurations (sans, FNTSM, …) qu'**à gains égaux**. `run_campagne.sh` écrit `gains.txt` dans le dossier et **refuse de mélanger**
  deux jeux de gains ; `analyse_campagne.py` affiche les gains lus.
```bash
CERCLE2="-p traj:=circle -p anchor:=robot -p radius:=0.3 -p v_ref:=0.12 -p ky:=100.0 -p kphi:=15.0 -p rate:=20.0 -p duration:=47.1 -p quant_mode:=sd -p log_extra:=true"
HUIT2="-p traj:=eight -p anchor:=robot -p a:=0.4 -p W:=0.2 -p ky:=100.0 -p kphi:=15.0 -p rate:=20.0 -p duration:=62.8 -p quant_mode:=sd -p log_extra:=true"
python3 tracking_node.py --ros-args $CERCLE2 $AVEC $FORT -p log_path:=g100_fort_cercle_avec.csv $VIZ     # un essai réel avec RViz
KY=100 KPHI=15 CASES="chocs_moy chocs_fort" CONFIGS="sans fntsm dob fntsm_dob" bash run_campagne.sh 3 campagne_g100               # campagne, cercle
KY=100 KPHI=15 FORME=huit CASES="chocs_moy chocs_fort" CONFIGS="sans fntsm dob fntsm_dob" bash run_campagne.sh 3 campagne_g100_huit # campagne, huit
python3 rviz_suivi.py --previsu --campagne chocs_fort:fntsm_dob --ros-args -p ky:=100.0 -p kphi:=15.0   # voir le retour sur la ligne sans robot
```
(`$AVEC`, `$FORT`, `$BLANC`, `$VIZ` : définis juste après « Peut-on encore réduire l'erreur ? », bloc « Raccourcis ».) **Depuis le 05/12 : `source raccourcis.sh` les définit tous (`CERCLE2 HUIT2 SANS FNTSM AVEC FORT BLANC VIZ LOIN10 LOIN18 LOIN25 DEC3 DEC5 DEC5CAP`) ; lancer `controle` avant chaque essai.** **Les entiers sont refusés par ROS** : écrire `100.0`, pas `100`, dans `-p ky:=…`
(`run_campagne.sh` accepte `KY=100`). Les chocs mesurent maintenant 1 s toutes les 4 s : si le retour est encore jugé trop lent, allonger la pause (`pert_period:=6.0`) est le
second levier (le choc, lui, reste le même).

**Résultat réel avec `ky` = 100, `kφ` = 15 (03/12, 1 essai chacun, erreur loggée moyenne / pic en mm ; entre parenthèses le jumeau, et à 30 / 6 l'essai réel précédent)** :

| Essai, `chocs_fort` | 30 / 6 (réel) | **100 / 15 (réel)** | 100 / 15 (jumeau) |
|---|---|---|---|
| Cercle, FNTSM + observateur | 21,0 / 37,5 | **8,2 / 23,0** | 8,2 / 23,1 |
| Cercle, sans boucle interne | 44,4 / 71,3 | **17,7 / 45,7** | 19,2 / 45,7 |
| Huit, FNTSM + observateur | 37,1 / 66,5 | **11,2 / 24,6** | 11,0 / 25,2 |
| Huit, sans boucle interne | 76,1 / 136,4 | **24,7 / 51,9** | 24,9 / 52,8 (*) |

(*) Jumeau recalculé sur la même base que le bandeau de RViz, **tout le suivi** (3 tirages : 24,9 / 24,9 / 24,9 et pics 53,1 / 52,8 / 52,8) ; sur la fenêtre à partir de 5 s utilisée par
`analyse_campagne.py`, la moyenne du jumeau est de 26,6 mm (tableau précédent).

Les gains 100 / 15 divisent l'erreur moyenne par **2,5 à 3,3** (cercle : 21,0 → 8,2 et 44,4 → 17,7 ; huit : 37,1 → 11,2 et 76,1 → 24,7), sans oscillation visible dans RViz, et le jumeau a **prévu les
valeurs réelles** à 8 % près pour les moyennes et à 3 % près pour les pics (23,0 / 23,1 ; 45,7 / 45,7 ; 24,6 / 25,2 ; 51,9 / 52,8). Dans RViz, la trace reste bien plus près de la ligne bleue
(FNTSM + observateur : presque dessus entre les chocs ; sans boucle interne, des écarts de 4 à 5 cm subsistent au pic de chaque choc). Pas encore essayé sur le robot : 150 / 20, les campagnes complètes.

**Mesurer le retour sur les logs réels** : `analyse_retour.py` calcule, à partir des logs, l'écart de la trace à la trajectoire (ce que montre RViz), puis après **chaque** choc le pic, l'écart
0,5 s avant le choc suivant et le temps de retour ; il trace la figure (écart en fonction du temps, bandes grises = chocs). **Définition du retour** : le robot est « revenu » si l'écart
**repasse sous 10 mm et y reste** jusqu'au choc suivant ; le temps de retour se compte depuis la fin du choc. (Une première version, utilisée le 03/12 au début, comptait le premier passage sous le seuil : elle prenait pour
un retour une trace qui **traverse** la ligne en s'en éloignant, surtout au croisement du huit, avec 75 mm d'écart juste après. Corrigé le jour même ; les décomptes de cette version ne sont pas repris.)
```bash
python3 analyse_retour.py fort_cercle_avec.csv g100_fort_cercle_avec.csv --etiquettes "FNTSM+obs 30/6" "FNTSM+obs 100/15" --fig retour_cercle_avec.png
python3 analyse_retour.py fort_cercle_sans.csv g100_fort_cercle_sans.csv --etiquettes "sans 30/6" "sans 100/15" --fig retour_cercle_sans.png
python3 analyse_retour.py fort_huit_avec.csv g100_fort_huit_avec.csv --etiquettes "FNTSM+obs 30/6" "FNTSM+obs 100/15" --fig retour_huit_avec.png
python3 analyse_retour.py fort_huit_sans.csv g100_fort_huit_sans.csv --etiquettes "sans 30/6" "sans 100/15" --fig retour_huit_sans.png
```
Options : `--t0 5.0 --periode 4.0 --duree-choc 1.0` (horaire de `chocs_moy` / `chocs_fort`, valeurs par défaut ; `--periode 5.0 --duree-choc 1.5` pour `rafales_w`), `--seuil 10`. Le dernier choc, trop près de la fin de l'essai
pour laisser une période de retour, est affiché mais **non compté**. Vérifié sur le jumeau : mêmes valeurs que l'étude ci-dessus (cercle, FNTSM + observateur : 3 à 6 chocs sur 10 revenus à 30 / 6, 10 sur 10 à 100 / 15 en 1,1 s ; huit, sans boucle : 0 sur 14 à 30 / 6, 3 sur 14 à 100 / 15).

**Résultat sur les logs réels (03/12, 1 essai chacun, `chocs_fort`, écart de la trace à la trajectoire en mm ; entre parenthèses le jumeau)** :

| Essai | Gains `ky` / `kφ` | Écart moyen / max | Pic moyen après un choc | Écart 0,5 s avant le choc suivant | Chocs revenus | Retour (s) |
|---|---|---|---|---|---|---|
| Cercle, FNTSM + observateur | 30 / 6 | 22,3 / 37,3 | 33,9 | 13,7 (12,8) | 3 sur 10 (3 à 6) | 2,9 (2,9) |
| | **100 / 15** | **8,2 / 23,0** | 21,7 | **0,4** (1,1) | **10 sur 10** (10) | **1,1** (1,1) |
| Cercle, sans boucle interne | 30 / 6 | 46,4 / 70,9 | 68,6 | 38,6 (44,5) | 0 sur 10 (0) | jamais |
| | **100 / 15** | **17,6 / 44,3** | 43,1 | **2,7** (2,2) | **10 sur 10** (10) | **1,9** (1,9) |
| Huit, FNTSM + observateur | 30 / 6 | 37,1 / 60,1 | 47,4 | 34,4 (27,1) | 0 sur 14 (0) | jamais |
| | **100 / 15** | **11,4 / 23,8** | 19,6 | **5,7** (4,6) | **14 sur 14** (14) | **2,0** (2,0) |
| Huit, sans boucle interne | 30 / 6 | 71,3 / 120,9 | 92,2 | 74,2 (73,1) | 0 sur 14 (0) | jamais |
| | **100 / 15** | **24,1 / 48,4** | 39,4 | **14,9** (15,2) | **4 sur 14** (3) | **2,4** (2,2) |

Un choc est « revenu » si l'écart repasse sous 10 mm et y reste jusqu'au choc suivant ; temps de retour moyen sur les chocs revenus, depuis la fin du choc ; entre parenthèses, le jumeau (tableau précédent).
Version corrigée de `analyse_retour.py`, relancée sur les logs réels le 03/12.

Ce que le tableau montre :
- **Avec les gains d'origine, le constat de l'encadrant est confirmé par les mesures** : 0,5 s avant le choc suivant, la trace est encore à 14 mm (cercle) et 34 mm (huit) de la ligne avec FNTSM + observateur, et à 39 mm (cercle)
  et 74 mm (huit) sans boucle interne ; le robot est revenu sous 10 mm avant le choc suivant **3 fois sur 24** avec FNTSM + observateur (3 sur 10 sur le cercle, 0 sur 14 sur le huit) et **jamais** sans boucle interne (0 sur 24).
- **À 100 / 15, le robot revient sur la ligne après chaque choc avec FNTSM + observateur** : 10 sur 10 sur le cercle (**1,1 s**), 14 sur 14 sur le huit (**2,0 s**) ; sans boucle interne, 10 sur 10 sur le cercle (1,9 s). Écart avant le choc suivant : 0,4 mm
  (de 0,1 à 0,6 mm selon le choc) sur le cercle, 5,7 mm sur le huit (1,5 à 10,0 mm) ; les 10 chocs du cercle donnent des pics presque identiques, 20,1 à 23,0 mm : l'essai est **reproductible**. **Sans boucle interne sur le huit : 4 sur 14 seulement**
  (2,4 s ; 14,9 mm avant le choc suivant, au-dessus de 10 mm pour 11 des 14 chocs).
- **Deux rôles distincts.** La boucle interne **divise le pic par 2** (cercle : 21,7 mm contre 43,1 mm sans ; huit : 19,6 mm contre 39,4 mm) ; les gains externes décident de la vitesse du retour (de « jamais » à 1 à 2 s). **Sur le huit, les gains externes seuls ne suffisent pas** : à 100 / 15,
  14 chocs sur 14 sont revenus avec la boucle interne contre 4 sur 14 sans, et l'écart avant le choc suivant est de 5,7 mm contre 14,9 mm. Les deux se complètent pour que la trace revienne sur la ligne **et** s'en écarte peu.
- **Accord avec le jumeau** : les décomptes et les temps de retour sont **les mêmes** pour 7 essais sur 8 (cercle : 3 sur 10 à 2,9 s, 0 sur 10, 10 sur 10 à 1,1 s et à 1,9 s ; huit : 0 sur 14 deux fois, 14 sur 14 à 2,0 s) ; seul le huit sans boucle interne à 100 / 15 diffère légèrement
  (4 sur 14 à 2,4 s contre 3 sur 14 à 2,2 s). À 100 / 15, l'écart avant le choc suivant est prévu à 1,1 mm près pour les quatre essais ; à 30 / 6, à 1 mm près pour deux essais (cercle avec FNTSM + observateur, huit sans boucle) et à 6 et 7 mm près pour les deux autres
  (cercle sans boucle : 38,6 contre 44,5 ; huit avec FNTSM + observateur : 34,4 contre 27,1). Huit sans boucle interne à 100 / 15 : 24,7 / 51,9 mm au bandeau de RViz contre 24,9 / 52,8 mm pour le jumeau sur la même base (tout le suivi ;
  26,6 mm sur la fenêtre à partir de 5 s de `analyse_campagne.py`).
- **Limites.** Un seul essai par configuration : la dispersion entre essais n'est pas mesurée (les campagnes à 3 essais la donneront). Les écarts moyens de ce tableau (distance de la trace à la ligne, après 5 s) diffèrent un peu des erreurs loggées des tableaux
  précédents (par exemple 22,3 contre 21,0 mm), qui mesurent l'écart au point de référence qui avance.

**Campagne à 3 essais, cercle, `ky` = 100, `kφ` = 15 (`campagne_g100`, 03/12 : 24 essais, ni arrêt de sécurité ni `/odom` figé signalés).** Erreur de position loggée moyenne (mm ; moyenne ± écart-type sur 3 essais ; entre parenthèses le jumeau) :

| Cas | Sans | FNTSM | Observateur seul | FNTSM + observateur |
|---|---|---|---|---|
| `chocs_moy` (+0,6 rad/s, 1 s) | 11,8 ± 0,3 (11,6) | 9,8 ± 3,2 (7,6) | 7,0 ± 0,4 (5,6) | **4,2 ± 0,2** (3,8) |
| `chocs_fort` (+1,0 rad/s, 1 s) | 19,4 ± 0,3 (19,2) | 14,2 ± 0,5 (14,0) | 12,2 ± 0,2 (11,5) | **9,3 ± 0,2** (8,2) |

Déviation de vitesse angulaire due à la perturbation (rad/s, moyenne des 3 essais ; sans / FNTSM / observateur seul / FNTSM + observateur) : `chocs_moy` +0,593 / +0,414 / +0,410 / **+0,288** (jumeau 0,597 / 0,393 / 0,355 / 0,238) ;
`chocs_fort` +0,862 / +0,712 / +0,664 / **+0,568** (jumeau 0,902 / 0,693 / 0,661 / 0,505).
- **L'ordre sans > FNTSM > observateur seul > FNTSM + observateur est confirmé sur le robot** pour l'erreur et pour la déviation de vitesse, dans les deux cas, et **il ne change pas** quand on corrige l'âge de la pose `/odom` (0, 40 ou 80 ms ; tableau de sensibilité de `analyse_campagne.py`).
- **Chocs forts : toutes les différences sont significatives** (IC95 à 95 % excluant 0, 3 paires sur 3) : FNTSM + observateur contre sans, **−10,1 ± 1,2 mm (−52 %)** ; contre FNTSM seul, −4,9 ± 1,8 mm (−35 %) ; observateur seul contre sans, −37 % ; FNTSM seul contre sans, −27 %. Erreur corrigée de l'âge (40 ms) : 20,0 → 11,3 mm, soit −43 %.
- **Chocs moyens** : FNTSM + observateur −65 % et observateur seul −41 % contre sans (significatifs) ; **FNTSM seul −17 %, non significatif** : un des trois essais, la **répétition 1** (bloc 1), est nettement plus haut (13,4 mm contre 8,5 et 7,5 pour les répétitions 3 et 2 ;
  écart-type 3,2 mm), alors que le jumeau prévoit 7,6 mm (−35 %). Ce que `resume_essais.csv` montre de cet essai : déviation de vitesse **normale** (+0,397 rad/s contre +0,410 et +0,436), agitation **normale** (0,030, comme la répétition 2), aucun gel d'`/odom` ; l'écart vient donc de la **position** et non de la commande.
  À titre de repère, la répétition 3 a un trou de 51 ms dans `/odom` (agitation de v 0,008 contre 0,003, de w 0,050 contre 0,030) sans effet visible sur l'erreur (8,5 mm). **Diagnostic choc par choc** (`analyse_retour.py`, écart de la trace à la ligne) : sur les 11 chocs de la répétition 1, **9 sont normaux** (pics de 14,0 à 17,7 mm, comme la répétition 2 : 16,5 à 17,7 mm ; retour sous 10 mm en 1,0 à 1,3 s) ;
  les **chocs 5 et 6** (t = 21 s et 25 s) ont un pic de **53,4 mm** et l'écart est encore de 50 mm juste avant le choc 6 : un **événement isolé** entre environ 21 et 28 s (retour sous 10 mm en 2,0 s après le choc 6), pas un décalage de tout l'essai. Écart moyen après 5 s : 9,1 mm
  (répétitions 2 et 3 : 7,1 et 7,3 mm). La répétition 1 n'est **pas écartée** des statistiques (écarter un essai après coup fausserait la comparaison) ; on la signale, avec la médiane (8,5 mm) à côté de la moyenne (9,8 mm).
  **Recherche d'une anomalie de mesure dans les trois logs** (pas de temps, saut de position, de cap et de vitesse angulaire mesurée d'un pas à l'autre) : **rien de net** pour la répétition 1. Pas de trou d'horloge (pas de temps maximal 0,051 s), saut de position maximal 12,4 mm
  (typique 5,2 mm ; répétitions 2 et 3 : 9,5 et 16,5 mm), saut de vitesse angulaire mesurée maximal 0,26 rad/s (comme la répétition 2 ; la répétition 3 va à 0,52). Seul indice : deux sauts de cap consécutifs de 0,083 et 0,079 rad à t = 24,75 et 24,85 s (typique 0,019 rad),
  du même ordre que ceux d'essais normaux (0,062 rad pour la répétition 2, 0,103 rad pour la répétition 3, avec une erreur normale) : il ne suffit pas à expliquer un écart de 50 mm. **Événement ponctuel de cause non identifiée**, signalé comme tel.
- **Jumeau** : les moyennes sont prévues à 1 à 2 % près pour `sans` (11,8 et 19,4 mm) et pour le FNTSM seul sur les chocs forts (14,2 mm) ; à 6 et 13 % près pour l'observateur seul et FNTSM + observateur sur les chocs forts ; à 11 et 25 % près pour ces deux configurations sur les chocs moyens ;
  à 29 % près pour le FNTSM seul sur les chocs moyens (essai aberrant compris). Le robot réel est un peu moins bien que le jumeau avec l'observateur : il estime en moyenne +0,19 / +0,20 rad/s de perturbation (`chocs_moy` / `chocs_fort`) contre +0,22 / +0,24 sur le jumeau (83 à 86 %).
- **Agitation de la commande** (rad/s par pas) plus élevée que sur le jumeau pour les configurations à boucle interne : FNTSM + observateur, `chocs_fort`, 0,060 ± 0,004 contre 0,045 (+33 %) ; `sans` 0,038 (jumeau 0,036) ; forte dispersion d'un essai à l'autre (`sans`, `chocs_fort` : 0,032 à 0,048).
  Aucune oscillation visible dans RViz ; le prix de la boucle interne est une commande 1,6 à 2 fois plus agitée que sans (FNTSM + observateur : 0,060 contre 0,038 à `chocs_fort`, 0,047 contre 0,023 à `chocs_moy`).
- **Limite** : 3 essais par cellule, donc des IC95 larges (loi de Student à 2 degrés de liberté) ; pas de vérité terrain au sol (`SOL=1` non utilisé), l'erreur de position loggée **sous-estime** l'erreur réelle (pose vieillie).

**Campagne à 3 essais, huit, `ky` = 100, `kφ` = 15 (`campagne_g100_huit`, 03/12 : 24 essais, 2 huits de 62,8 s chacun).** Erreur de position loggée moyenne (mm ; moyenne ± écart-type sur 3 essais ; entre parenthèses le jumeau ;
dernière ligne de chaque case : sans les quatre essais suspects décrits plus bas, 2 essais au lieu de 3) :

| Cas | Sans | FNTSM | Observateur seul | FNTSM + observateur |
|---|---|---|---|---|
| `chocs_moy` | 16,9 ± 0,4 (16,8) | 11,1 ± 0,3 (10,6) | 8,4 ± 1,9 (6,3) ; *sans suspect : 7,3 ± 0,2* | **5,0 ± 0,4** (4,3) ; *4,7 ± 0,0* |
| `chocs_fort` | 26,7 ± 0,5 (26,6) | 20,4 ± 0,4 (19,7) | 17,6 ± 0,8 (15,2) ; *17,1 ± 0,1* | **12,5 ± 0,5** (11,0) ; *12,6 ± 0,4* |

Déviation de vitesse angulaire due à la perturbation (rad/s ; sans / FNTSM / observateur seul / FNTSM + observateur) : `chocs_moy` +0,420 / +0,369 / +0,344 / **+0,258** ; `chocs_fort` +0,770 / +0,685 / +0,638 / **+0,552**.
- **L'ordre sans > FNTSM > observateur seul > FNTSM + observateur est confirmé sur le huit**, pour l'erreur et pour la déviation de vitesse, et il ne change pas avec l'âge supposé de la pose `/odom` (0, 40 ou 80 ms ; par exemple `chocs_moy` à 80 ms : 18,0 / 12,8 / 10,7 / 8,0 mm).
- **FNTSM + observateur contre sans** : **−71 %** (`chocs_moy`) et **−53 %** (`chocs_fort`) sur l'erreur loggée ; contre le FNTSM seul, −55 % et −39 % ; toutes ces différences sont significatives (IC95 excluant 0, 3 paires sur 3). Sur la déviation de vitesse : −39 % et −28 % contre sans (significatif).
- **Ce qui ne se distingue pas sur le huit** : l'observateur seul et le FNTSM seul (erreur : −25 % et −14 %, IC95 contenant 0) ; le FNTSM seul et sans sur la déviation de vitesse (−12 % et −11 %, IC95 contenant 0), alors que le FNTSM seul réduit l'erreur de position de 34 % et 23 %.
- **Jumeau** : prévu à 0,6 % et 0,4 % près pour `sans`, à 4 à 5 % près pour le FNTSM seul, à 14 à 33 % près (sur les 3 essais ; 9 à 16 % sans les essais suspects) pour les configurations avec observateur : comme sur le cercle, le robot réel est un peu moins bon que le jumeau avec l'observateur
  (perturbation estimée : +0,19 à +0,22 rad/s).
- **Agitation de la commande** plus faible que sur le cercle : 0,016 / 0,023 / 0,025 / 0,033 rad/s par pas à `chocs_moy` et 0,023 / 0,031 / 0,032 / 0,045 à `chocs_fort` (mêmes configurations).

**Incidents pendant la campagne du huit (à écrire dans le rapport).**
- **Le robot s'est bloqué contre une chaise** à un moment non relevé, puis a été remis en place à la main. L'essai concerné n'est pas identifié avec certitude : s'il était en marche, le candidat est `chocs_moy` / observateur seul / bloc 2 (pic de 92 mm à t ≈ 22 s, contre 18,7 mm pour les deux autres) ;
  si c'était entre deux essais (la pause entre les blocs 2 et 3 a duré 2 min 35 s au lieu de 17 s), il n'y a rien à corriger, car chaque essai ancre sa trajectoire sur la pose de départ du robot. **Leçon : dégager la zone libre de 1,2 × 1,2 m de tout meuble avant la campagne.**
- **Trois coupures de `/odom`** de 0,45 à 0,85 s, suivies d'un saut de position de 44 à 63 mm en un pas (le maximum physique est de 10 à 12 mm) : `chocs_fort` / observateur seul / bloc 1 (0,85 s ; 63 mm), `chocs_fort` / FNTSM + observateur / bloc 2 (0,45 s ; 44 mm), `chocs_moy` / FNTSM + observateur / bloc 2 (0,55 s ; 46 mm).
  Cause non établie ; l'essai `chocs_fort` / observateur seul / bloc 1 coïncide avec l'exécution de `analyse_retour.py` sur le même PC pendant la campagne (hypothèse non vérifiée). **Règle : ne rien lancer d'autre sur le PC pendant une campagne** (ni analyse, ni figure, ni enregistrement).
- **Poses répétées dans quatre essais du bloc 3** (10 à 20 s de lignes de log avec la même pose) : **sans gravité**. Le nœud échantillonne à 20 Hz un `/odom` publié à 20 Hz (mesuré le 03/12 : 19,8 à 20,0 Hz, intervalles de 38 à 69 ms, `ros2 topic hz /odom`) ; selon la dérive de phase, il relit parfois le même message. Les erreurs de ces essais sont normales.
- **Analyse de sensibilité** : sans les quatre essais suspects (`--exclure chocs_moy:dob:2,chocs_fort:dob:1,chocs_fort:fntsm_dob:2,chocs_moy:fntsm_dob:2`), les moyennes de cellule bougent de 1,1 mm au plus (observateur seul, `chocs_moy` : 8,4 → 7,3 mm ; les trois autres de 0,1 à 0,5 mm) et l'ordre des configurations ne change pas.
  Les résultats principaux ci-dessus gardent **tous les essais** (aucune exclusion après coup sur le résultat) ; l'écart-type de l'observateur seul aux chocs moyens (1,9 mm) vient de l'essai à 92 mm.

**Peut-on encore réduire l'erreur ? (étude du jumeau, 03/12, posée avant la phase des perturbations physiques).** Jumeau, `chocs_fort`, FNTSM + observateur, 1 tirage ; écart de la trace à la ligne, moyen / maximal en mm.
- **Les réglages de la boucle interne sont au plancher.** 36 combinaisons testées (`dob_tau` de 0,3 à 0,1 s, `corr_tau` de 0,2 à 0, `dvd_tau` de 0,3 à 0,15, `k1` / `k2` de 5 / 1 à 12 / 2, gains externes 100 / 15) : au mieux **−8 % sur la moyenne et −15 % sur le pic** sur le cercle (7,7 / 23,1 → 7,1 / 19,6 mm),
  **−3 % et −11 %** sur le huit (10,4 / 25,1 → 10,1 / 22,4 mm), avec une commande environ 30 % plus agitée et moins de marge aux retards. Cela ne vaut pas un changement de réglage. Le pic de 20 à 30 mm pendant un choc de 1 rad/s et 1 s vient des retards (commande, pose `/odom`)
  et du temps que met l'observateur à estimer la perturbation : aucune boucle réglée sur ce robot ne peut l'annuler.
- **Le levier restant est le gain externe.** Jumeau, FNTSM + observateur (nominal ; avec 80 ms de retard supplémentaire, ce qui colle mieux aux essais réels, voir plus bas ; avec 100 ms de retard supplémentaire et une pose vieillie de 80 ms, comme marge) :

| Forme | Gains `ky` / `kφ` | Nominal | Retard +80 ms (agitation de w) | Marge : +100 ms, pose 80 ms (écart avant le choc suivant) |
|---|---|---|---|---|
| Cercle | **100 / 15** | 7,7 / 23,1 | 9,0 / 27,6 (0,068) | 9,3 / 30,9 (1,4 mm) |
| | 125 / 17 | 6,5 / 21,2 | 7,7 / 26,2 (0,081) | 7,6 / 28,8 (2,6 mm) |
| | 150 / 20 | 5,5 / 18,8 | 6,9 / 25,3 (0,106) | 6,9 / 24,7 (4,3 mm) |
| | 200 / 25 | 4,3 / 15,2 | 6,6 / 24,6 (0,151) | 7,4 / 19,1 (5,8 mm) |
| Huit | **100 / 15** | 10,4 / 25,1 | 11,9 / 29,1 (0,049) | 12,7 / 33,5 (6,5 mm ; 12 chocs sur 14 revenus) |
| | 125 / 17 | 8,6 / 22,5 | 9,9 / 26,2 (0,055) | 10,5 / 30,6 (4,6 mm) |
| | 150 / 20 | 7,3 / 20,1 | 8,4 / 23,9 (0,065) | 8,8 / 28,4 (3,4 mm) |
| | 200 / 25 | 5,7 / 16,9 | 6,7 / 21,0 (0,086) | 7,2 / 26,2 (2,7 mm) |

  Avec 80 ms de retard supplémentaire, **150 / 20 réduit la moyenne de 23 % (cercle) et de 29 % (huit) et le pic de 8 % et de 18 %**, au prix d'une commande 56 % et 33 % plus agitée. Sur le cercle, la marge se réduit (écart avant le choc suivant de 1,4 à 4,3 mm avec +100 ms : début d'oscillation) ;
  **200 / 25 est à écarter** (agitation ×2, signes d'oscillation dès +100 ms sur le cercle : 5,8 mm avant le choc suivant). Sans boucle interne, les gains externes comptent encore plus (huit, `chocs_fort`, chocs revenus : 100 / 15 → 3 sur 14, 150 / 20 → 12 sur 14, 200 / 25 → 14 sur 14).
- **Calage du jumeau sur le robot réel.** Sur les 16 moyennes réelles (cercle et huit × 4 configurations × 2 cas), le jumeau s'ajuste mieux avec **60 à 80 ms de retard supplémentaire** (somme des carrés des écarts relatifs en logarithme : 0,29 → 0,10) : le robot réel avec observateur est un peu moins bon que le jumeau nominal.
  L'ajustement est plat entre 60 et 80 ms et moins bon pour `sans` : à lire comme une **marge de sécurité**, pas comme une identification.
- **Recommandation.** Garder **100 / 15** comme série de référence (les deux campagnes sont faites, et il faut comparer à gains égaux). Le gain restant (−23 à −29 % sur la moyenne) est réel mais modeste ; un essai réel à 150 / 20 (huit puis cercle, FNTSM + observateur, `chocs_fort`, un seul essai, RViz ouvert pour guetter une oscillation)
  attendrait environ 8 mm au huit et 6 à 7 mm au cercle (écart moyen de la trace à la ligne, comme `analyse_retour.py`) contre 11,4 et 8,2 mm à 100 / 15. À ne tenter que si l'on veut un troisième jeu de gains pour la démonstration.

**Raccourcis** (à coller dans **chaque** terminal neuf, après `source ~/projet_fntsm/env.sh` et `cd ~/projet_fntsm/src/tb3_fntsm/scripts` ; ils reprennent exactement les options de `run_campagne.sh`) :
```bash
CERCLE2="-p traj:=circle -p anchor:=robot -p radius:=0.3 -p v_ref:=0.12 -p ky:=100.0 -p kphi:=15.0 -p rate:=20.0 -p duration:=47.1 -p quant_mode:=sd -p log_extra:=true"
HUIT2="-p traj:=eight -p anchor:=robot -p a:=0.4 -p W:=0.2 -p ky:=100.0 -p kphi:=15.0 -p rate:=20.0 -p duration:=62.8 -p quant_mode:=sd -p log_extra:=true"
SANS="-p inner_loop:=none"
AVEC="-p inner_loop:=fntsm_dob -p corr_tau:=0.2 -p dvd_tau:=0.3 -p dob_tau:=0.3"          # FNTSM + observateur
FORT="-p pert_w_bias:=1.0 -p pert_t0:=5.0 -p pert_t1:=1000.0 -p pert_period:=4.0 -p pert_on:=1.0"   # chocs_fort : +1,0 rad/s, 1 s toutes les 4 s
BLANC="-p pert_cue:=true -p pert_t0:=5.0 -p pert_t1:=1000.0 -p pert_period:=4.0 -p pert_on:=1.0"    # signal seulement, RIEN n'est appliqué (souffleur)
VIZ="-p viz:=true -p wait_go:=true"                                                      # RViz + départ à la touche Entrée
```

**Essai réel à 150 / 20 (facultatif, un essai chacun, FNTSM + observateur, `chocs_fort`, RViz ouvert).** Terminal 1 : `python3 rviz_suivi.py --depart`. Terminal 2 :
```bash
python3 tracking_node.py --ros-args $HUIT2 $AVEC $FORT -p ky:=150.0 -p kphi:=20.0 -p log_path:=g150_fort_huit_avec.csv $VIZ       # le dernier -p l'emporte sur celui de $HUIT2
# attendre le cadre PRET dans RViz, une main sur Ctrl+C (terminal 2), puis Entrée dans le terminal 1 ; puis, robot arrêté et replacé :
python3 tracking_node.py --ros-args $CERCLE2 $AVEC $FORT -p ky:=150.0 -p kphi:=20.0 -p log_path:=g150_fort_cercle_avec.csv $VIZ
# comparaison avec l'essai réel à 100 / 15 (même config) et avec les 3 essais de la campagne à 100 / 15 (dispersion) :
python3 analyse_retour.py g100_fort_huit_avec.csv g150_fort_huit_avec.csv --etiquettes "100/15" "150/20" --fig retour_huit_150.png
python3 analyse_retour.py g100_fort_cercle_avec.csv g150_fort_cercle_avec.csv --etiquettes "100/15" "150/20" --fig retour_cercle_150.png
python3 analyse_retour.py campagne_g100_huit/chocs_fort__fntsm_dob__0{1,2,3}.csv g150_fort_huit_avec.csv --sans-tableau
python3 analyse_retour.py campagne_g100/chocs_fort__fntsm_dob__0{1,2,3}.csv g150_fort_cercle_avec.csv --sans-tableau
```
(Relancer aussi `rviz_suivi.py --depart` dans le terminal 1 avant le second essai.) **Lecture** (colonnes « moyen », « max », « revenus », « agit. w » de `analyse_retour.py`) : **adopter 150 / 20 pour la démonstration seulement si** (a) aucune oscillation visible (trace lisse dans RViz, pas de tremblement ni de bruit de moteur irrégulier) ; (b) l'agitation de w ne dépasse pas **1,8 fois** celle du même essai à 100 / 15 (le jumeau annonce ×1,3 au huit, ×1,6 au cercle) ; (c) l'écart moyen baisse d'**au moins 15 %** par rapport à la moyenne des 3 essais de campagne (un seul essai : s'il est entre la valeur à 100 / 15 et −15 %, c'est dans la dispersion, ne rien conclure). Sinon, **rester à 100 / 15**. Dans tous les cas, **le souffleur se fait à 100 / 15** (série de référence, comparable aux chocs logiciels).

**Résultat réel à 150 / 20 (04/12, un essai chacun, FNTSM + observateur, `chocs_fort`, comparé aux 3 essais de la campagne à 100 / 15 ; écart de la trace à la ligne, mm).**

| | Écart moyen | Maximum | Retour sous 10 mm | Écart avant le choc suivant | Agitation de w |
|---|---|---|---|---|---|
| Huit, 100 / 15 (3 essais de campagne) | 11,7 (11,2 à 12,2) | 25,4 | 2,1 à 2,2 s | 5,2 à 6,6 | 0,041 à 0,048 |
| Huit, **150 / 20** | **8,1** (−31 %) | **19,9** (−22 %) | **1,3 s** | **2,6** | 0,046 (+2 %) |
| Cercle, 100 / 15 (3 essais de campagne) | 8,5 (8,4 à 8,8) | 27,5 | 1,2 s | 0,4 à 0,5 | 0,056 à 0,064 |
| Cercle, **150 / 20** | **5,6** (−34 %) | **19,2** (−30 %) | **0,7 s** | 0,5 | 0,064 (+8 %) |

Les trois critères sont remplis : gain de 31 % et 34 % sur la moyenne (la dispersion entre répétitions à 100 / 15 est de l'ordre de 0,5 mm au huit et 0,2 mm au cercle, l'écart est donc bien supérieur), **14 chocs sur 14 (huit) et 10 sur 10 (cercle) revenus**, agitation de w presque inchangée (le jumeau prévoyait +33 % et +56 % avec 80 ms de retard supplémentaire : le robot réel est meilleur que cette marge), pas d'oscillation visible sur les traces RViz. Le jumeau prévoyait 8 mm (huit) et 6 à 7 mm (cercle) : **le réel confirme la prédiction**. Réserve : **un seul essai par forme à 150 / 20**, pas une campagne. **Décision** : 150 / 20 est retenu comme **résultat complémentaire** (extension du réglage des gains externes) ; la campagne du souffleur reste à **100 / 15** (série de référence, voir plus bas), avec en option 3 essais supplémentaires à 150 / 20 (FNTSM + observateur) pour voir si le gain se retrouve face à une force réelle.

### Étape 10 bis : départ décalé, puis perturbation  🔧 prêt, jamais essayé sur le robot

**But (demande du 05/12).** Les perturbations faibles et le nominal ne séparent pas les configurations : toutes sont « plus que bonnes ».
On met le robot dans une situation plus exigeante : **il démarre à quelques centimètres de sa trajectoire** et doit la rejoindre, puis une perturbation
physique peut s'ajouter.

**Ce qui est fait.**
- `tracking_node.py` : paramètres `start_dx` (m, devant), `start_dy` (m, à gauche), `start_dphi_deg` (cap), valables avec `anchor:=robot` ; bornés à ±0,40 m et ±45°
  (valeur au-delà ramenée à la limite, avec un avertissement) ; mode `article` imposé ; le nœud avertit si le robot a bougé entre son lancement et le départ
  (la trajectoire est ancrée sur la pose du lancement : **ne plus toucher le robot après le lancement du nœud**) ; la configuration publiée à RViz indique le mode réel ; **au lancement, le nœud dit si le robot est DANS ou HORS de la surface délimitée par la trajectoire, et à quelle distance de celle-ci**
  (règle pair-impair sur un tour complet ; il avertit « SUR la trajectoire » si la distance est inférieure à 2 cm).
- `raccourcis.sh` : **`LOIN10`, `LOIN18`, `LOIN25`** (huit : robot HORS de la surface, à environ 10, 18 et 26 cm de la trajectoire, derrière à droite du point de croisement) ; petits décalages
  `DEC3`, `DEC5`, `DEC5CAP` (au cercle ; **au huit, 5 cm à gauche laissent le robot SUR l'autre branche de la trajectoire : distance 0,0 cm, première version de cette étape à écarter**) ; `FNTSM` (FNTSM sans observateur, comme `run_campagne.sh`).
- `analyse_depart.py` (voir son en-tête) : écart de départ réel, temps pour passer sous 10 mm et y rester 1 s (**distance au point de référence** : la distance à la trace ne
  convient pas au huit, dont deux branches se croisent au départ, un robot décalé s'y trouve déjà sur l'autre branche), pic, erreur moyenne sur les 10 premières secondes, écart
  ensuite, effort de commande, perturbations ressenties ; figure (courbe et vue de dessus).
- `analyse_retour.py --ressenti --base 9 12` et `rviz_suivi.py --base 9 12` : le bruit de fond de l'observateur est mesuré **après** la convergence (défaut : 1 à 4 s, qui tomberait dans la
  convergence).

**Testé** sur un jumeau **reconstruit à la hâte** (`robot_model_sim.py` n'était pas dans l'espace de travail : premier ordre avec retard pur, mêmes K, retard et constante que ceux de `jumeau.py` ; **valeurs indicatives, pas le jumeau validé du PC** ; l'ordre (K, retard, constante) a d'abord été supposé à l'envers, puis corrigé le 08/12 d'après `inner_loop.py` du PC (`td_v` = 0,11 s, `td_w` = 0,04 s) : les résultats ne changent presque pas, 2,5 / 4,2 / 5,1 s au lieu de 2,5 / 4,2 / 5,2 s),
boucle externe seule, `sans`, huit 100 / 15 (le `inner_loop.py` disponible ici est l'ancienne version, sans observateur : **ni `fntsm` ni `fntsm_dob` simulés**) :
**départs éloignés (`LOIN`)** : 10 / 18 / 25 cm de la trajectoire (composantes dx = dy) → distance au point de référence au 1er pas 144 / 257 / 356 mm, passage sous 10 mm en 2,5 / 4,2 / 5,2 s, |v| à la limite de roue (0,205 m/s), |w| ≤ 0,74 / 1,07 / 1,27 rad/s, **aucune marche arrière**, aucun dépassement notable ensuite ;
emprise de l'essai (robot au départ en (0, 0), x devant, y à gauche, trajectoire et trace) : x et y de −27 à +48 cm (10 cm), −19 à +56 (18 cm), −12 à +62 (25 cm) : **prévoir 10 cm de marge** ;
petits écarts (3 à 5 cm) : sous 10 mm en ≈ 2 s ; un écart de 40 cm est la limite ; l'écart de départ au-delà des bornes est ramené à la borne ; le mode `hybrid` est bien remplacé par `article` ; avertissement de robot déplacé vérifié ;
position DANS / HORS de la surface et distance vérifiées par calcul (10 cm : HORS, 10,1 cm ; 18 cm : HORS, 18,4 cm ; 25 cm : HORS, 26,2 cm ; 5 cm à gauche : à 0,0 cm de la trajectoire) ;
détecteur de perturbation ressentie avec `--base` vérifié sur un signal de synthèse.
**Non testé** : le nœud sur le vrai robot, `fntsm` et `fntsm_dob` avec un départ décalé, RViz avec la trajectoire décalée, `analyse_depart.py` sur un vrai log.

**À savoir.** (1) Le décalage est imposé **par logiciel** : exact et identique d'un essai à l'autre, contrairement au souffleur ; il ne dépend pas du glissement. (2) La boucle externe (Kanayama) est la même
pour toutes les configurations : le décalage éprouve donc surtout **comment la boucle interne exécute les grandes commandes du rattrapage** ; on ne sait pas d'avance si cela sépare les configurations, l'essai le dira.
(3) L'observateur peut réagir au rattrapage lui-même (commandes fortes, retard) : `analyse_depart.py` signale toute perturbation « ressentie » qui commence pendant la convergence. (4) Souffler **après** 12 s de suivi
pour ne pas fausser le bruit de fond de l'observateur (fenêtre 9 à 12 s). (5) Ce premier essai est **sans souffleur** : la distance utile du souffleur reste à établir (essai par paliers de l'étape 10).

**Résultats réels (05/12 et 08/12, huit 100 / 15, un passage, `$LOIN10` : robot à 100 mm devant et 100 mm à gauche du début de la trajectoire, HORS de la surface, à 10,1 cm de la trajectoire).**
Départ décalé appliqué comme demandé sur le robot réel (écart au 1er pas : 100,0 / 100,0 mm, 0°). **Essais SANS poussée, un essai chacun** :

| | `sans` | `fntsm` | `fntsm_dob` |
|---|---|---|---|
| passage sous 10 mm (1 s de suite) | 2,5 s | 3,1 s | 3,2 s |
| plus grand écart avant la convergence | 161,1 mm | 158,3 mm | 155,4 mm |
| écart moyen 0–10 s | 25,9 mm | 24,5 mm | 24,4 mm |
| écart de la trace ensuite : moyen / max | 2,9 / 8,5 mm | 0,9 / 9,1 mm | 0,8 / 8,7 mm |

**Constat** : le rattrapage est presque identique (la boucle externe est la même) ; les différences de 1 à 3 mm sur le pic et la moyenne sont de l'ordre de la variation d'un essai à l'autre (une seule répétition) ; la différence se voit **après** la convergence (2,9 contre 0,9 et 0,8 mm), comme au nominal. **Le départ décalé seul ne sépare pas les configurations.**
**Essais AVEC poussées au pied** (« juste pour tester » : force, nombre et instants inconnus, non répétables ; `sans` et `fntsm` du 08/12 avec un départ un peu différent, +7 / −8 mm et −5° car le robot avait bougé avant le départ ; `fntsm_dob` du 05/12 18:51) :
écart de la trace ensuite, moyen / max : `sans` **9,2 / 37,5 mm**, `fntsm` **5,1 / 15,5 mm**, `fntsm_dob` **2,0 / 9,6 mm** (contre 2,9 / 8,5, 0,9 / 9,1 et 0,8 / 8,7 mm sans poussée). L'ordre est celui attendu, mais **ce n'est qu'un aperçu** : poussées différentes d'un essai à l'autre, un essai par cellule. L'observateur a ressenti 4 poussées après la convergence (11,2 à 13,5 s, 15,3 à 16,5 s, 27,5 à 28,5 s, 30,5 à 30,8 s).
**Fausse alerte de l'observateur au rattrapage** (confirmée le 08/12 11:44 : l'estimateur hors ligne la reproduit exactement sur un essai sans poussée) : dans les deux essais `fntsm_dob` disponibles, il signale une perturbation pendant ou juste après le rattrapage (1,8 à 2,5 s ; et, sans aucune poussée, 3,7 à 4,3 s avec `dh_w` plafonné à 0,30 rad/s alors que `w_sent` passe de −0,62 à −1,32 rad/s en 0,3 s). Lecture (non démontrée) : l'observateur réagit à la variation rapide de la commande, pas à une force. Conséquence : ne pas compter les évènements avant ≈ 6 s (`--base` de `rviz_suivi.py` et `analyse_*.py`) ; à vérifier avec la colonne `|w| ext.` (demande de la boucle externe) contre `|w| env.` (envoyée) de `analyse_depart.py`, qui couvre maintenant les 10 premières secondes et non plus seulement jusqu'à la convergence.

**Essai pilote** (3 essais, un par configuration, même écart, logs aux noms distincts) :
```
# Terminal 1 (RViz ; --base : bruit de fond de l'observateur mesuré de 9 à 12 s)
python3 rviz_suivi.py --depart --base 9 12
# Terminal 2
source ~/projet_fntsm/env.sh; cd ~/projet_fntsm/src/tb3_fntsm/scripts; source raccourcis.sh; controle
python3 verif_lien.py --duree 10
python3 tracking_node.py --ros-args $HUIT2 $AVEC $LOIN10 -p duration:=31.4 -p log_path:=loin10_fntsm_dob_a.csv $VIZ     # puis $FNTSM, puis $SANS
# analyse
python3 analyse_depart.py loin10_sans_a.csv loin10_fntsm_a.csv loin10_fntsm_dob_a.csv --etiquettes sans fntsm fntsm_dob --fig loin10.png
```
Avant la touche Entrée, vérifier dans le terminal du nœud : `DEPART DECALE : debut de trajectoire a +10.0 cm devant, +10.0 cm a gauche`, **`le robot est HORS de la surface delimitee par la trajectoire, a 10.1 cm`**, `mode article` et la boucle interne voulue.
Commencer par `$LOIN10`, puis `$LOIN18`, puis `$LOIN25` (un seul niveau pour les trois configurations, même écart). Le robot doit avoir de la place : voir l'emprise ci-dessus (≈ 75 cm sur 75 cm dans le repère du robot).

**Série « départ décalé + perturbation physique » (08/12, `run_campagne.sh`, cas `loin10`, `loin10_pousse`, `loin10_souffle`).** Décision du 08/12 (« fais le meilleur choix ») :
**poussées au pied répétées**, au hasard, avec la perturbation datée *après coup* sur le log, et le **souffleur Makita** en second cas (demande du 08/12 11:23 : ne pas l'oublier). Ordre d'exécution : `loin10` (référence, sans perturbation), `loin10_pousse`, puis `loin10_souffle` quand la distance du souffleur est établie.

| Cas | Ce qui est fait | Perturbation | Ce que le nœud sait |
|---|---|---|---|
| `loin10` | départ décalé de 10 cm devant / 10 cm à gauche (HORS du huit, mode `article`) | aucune | — |
| `loin10_pousse` | idem | **poussées du pied de 12 à 27 s**, 4 à 6, à des instants libres (jamais deux à moins de 2 s) | seulement l'ouverture de la fenêtre (`POUSSER` à 12 s, `STOP` à 27 s) : **la commande ne peut pas prévoir une poussée** |
| `loin10_souffle` | idem | souffleur Makita **à des instants libres** de 12 à 27 s (fenêtre `SOUFFLER LIBREMENT` … `STOP`) : rafales irrégulières de 0,5 à 2 s, jamais deux à moins de 2 s ; `DIST=` obligatoire | seule la fenêtre est signalée, rien n'est appliqué (09/12 : remplace l'ancien horaire fixe 12, 16, 20, 24, 28 s) |
| `souffle_libre` | **départ normal** (cercle ou huit) | souffleur Makita **à des instants libres** de 5 s à (durée − 2 s) : même protocole ; `DIST=` obligatoire ; le nombre de rafales est demandé après l'essai (`poussees.csv`) | seule la fenêtre est signalée, rien n'est appliqué |

- **Huit seulement** (`FORME=huit`, refus sinon) : à 10 cm devant / 10 cm à gauche le robot est HORS de la surface du huit ; au cercle ce point est *dans* la surface. Un seul huit par essai (`TOURS=1`, 31,4 s). **Gains 100 / 15** (`KY=100 KPHI=15`) comme les essais déjà faits ; le dossier refuse d'autres gains.
- **Le robot est replacé sur son repère avant CHAQUE essai** (invite à l'écran) : le nœud ancre la trajectoire sur la pose du robot au lancement ; sans replacement, le départ dériverait d'un essai à l'autre et sortirait de la zone libre. Après chaque essai `loin10_pousse`, le script demande **le nombre de poussées données** (`poussees.csv`).
- **Pourquoi des poussées libres plutôt qu'un horaire** : la demande de l'encadrant est des perturbations aléatoires et indépendantes de la commande. Revers : la force n'est pas mesurée et diffère d'un essai à l'autre. On en tient compte par (i) **la même personne, le même pied, la même force modérée**, (ii) l'ordre **aléatoire** des essais par blocs, (iii) une **dose de perturbation estimée sur le log** par `obs_hl.py` (même définition pour les trois configurations) pour rapporter l'écart à la dose.
- **Souffleur** : la distance utile **n'est pas encore établie** (aucun effet constaté à 1,5 m et plus ; effet fort et incontrôlé à 5 cm). `DIST` est donc un paramètre obligatoire, noté dans `souffleur_distance.txt` ; **un dossier = une distance**. L'essai par paliers (étape 10) reste à faire pour la choisir.

**`obs_hl.py` : estimateur de perturbation hors ligne.** Les essais `sans` et `fntsm` n'ont pas d'observateur et donc pas de colonnes `dh_v` / `dh_w` : on ne peut pas y dater les poussées. `obs_hl.py` recalcule l'estimation à partir du log (`v_cmd`, `w_cmd`, `v_meas`, `w_meas` : `log_extra:=true`) avec la même définition que l'observateur embarqué (modèle de `inner_loop.py` : gain 0,997 / 0,947, retard 0,11 / 0,04 s, constante 0,06 / 0,09 s ; filtre 0,3 s ; plafond 0,06 m/s et 0,30 rad/s ; nul avant 0,5 s). `analyse_depart.py` et `analyse_retour.py --ressenti --hors-ligne` l'utilisent ; `analyse_depart.py` l'utilise d'office pour un log sans `dh_*`.
Testé **sur le jumeau seulement** (le vrai observateur n'y est pas) : 5 rafales de +1,0 rad/s retrouvées à 0,2 s près (12,2 à 13,8 s pour 12 à 13 s), aucune fausse alerte sans perturbation (bruit de fond 0,002 rad/s), aucune fausse alerte au rattrapage avec un retard de modèle faux de 30 ou 60 ms ; limites : une poussée plus courte que ≈ 0,4 s et plus faible que ≈ 0,2 rad/s n'est pas vue (filtre de 0,3 s), l'estimation est plafonnée à 0,30 rad/s (une poussée forte donne une dose sous-estimée), et une force reprise par l'adhérence des roues n'apparaît pas dans `/odom`. **Validé sur vos logs réels le 08/12 (11:44)** : `loin10_fntsm_dob_a.csv` (avec poussées) : corrélation **1,000** avec `dh_w` embarqué, écart quadratique moyen < 0,0001 rad/s, pics 0,300 / 0,300 ; rattrapage (1,5 à 6 s) 0,280 / 0,280 ; `…_np.csv` (sans poussée) : rien à juger après 6 s, et au rattrapage 0,300 / 0,300. L'estimateur reproduit donc l'observateur embarqué, **y compris le pic de 0,30 rad/s du rattrapage** : ce pic vient bien du calcul de l'observateur (écart entre la vitesse mesurée et la réponse du modèle pendant la variation rapide de la commande), il n'y avait aucune poussée dans cet essai. Validation faite sur la configuration `fntsm_dob` seulement ; pour `sans` et `fntsm`, l'estimateur est supposé valable (même signal `v_cmd` / `w_cmd`), non vérifié par une mesure indépendante. Pour revérifier sur un autre log :
```
python3 obs_hl.py --valider loin10_fntsm_dob_a.csv loin10_fntsm_dob_np.csv
```
Il compare l'estimation recalculée à `dh_w` / `dh_v` enregistrés **à partir de 6 s** (après le rattrapage, où l'observateur embarqué réagit à la commande, voir plus haut) et seulement sur un axe où le signal embarqué est assez fort ; « BON ACCORD » = corrélation > 0,9 sur chaque axe jugé. `loin10_fntsm_dob_a.csv` (avec poussées) est le bon log pour juger ; `…_np.csv` (sans poussée) doit répondre « RIEN À JUGER » (si l'estimateur y voit une perturbation que l'observateur ne voit pas, ou l'inverse, c'est aussi une information). Sinon ne pas s'en servir et me transmettre la sortie. Les premières secondes ne sont pas comparées : l'observateur embarqué part d'un état que le log ne contient pas. Le rattrapage (1,5 à 6 s) est affiché pour information : c'est là qu'on saura si la fausse alerte de 3,8 s (0,30 rad/s) vient bien du modèle.

**Résultats réels de la série (08/12, 30 essais, état final de 13:12 après reprises, huit, 100 / 15, 5 blocs, `campagne_loin`).** Moyenne (écart-type) sur 5 blocs, mm. « Fenêtre » = écart de la trace à la trajectoire pendant la seule fenêtre de perturbation (12 à 28 s), la mesure à retenir :

| | `sans` | `fntsm` | `fntsm_dob` |
|---|---|---|---|
| Sans poussée : moyenne (ensuite) | 3,2 (0,2) | 0,9 (0,0) | 0,8 (0,0) |
| Sans poussée : moyenne / maximum, fenêtre | 2,9 / 7,0 | 0,8 / 1,7 | 0,5 / 1,3 |
| Temps pour passer sous 10 mm (s), sans poussée | 2,4 (0,1) | 3,0 (0,0) | 3,3 (0,0) |
| **Avec poussées : moyenne, fenêtre** | **4,3 (1,7)** | **2,6 (0,8)** | **1,8 (0,9)** |
| **Avec poussées : maximum, fenêtre** | **12,8 (6,1)** | **8,3 (4,5)** | **6,7 (2,6)** |
| Surcoût de la poussée, moyenne / maximum (fenêtre) | +1,4 / +5,8 | +1,8 / +6,6 | +1,3 / +5,5 |
| **Par poussée détectée** : pic de l'écart (mm) | **9,7 (3,7)** (23 poussées) | **5,7 (1,4)** (23) | **4,2 (1,6)** (28) |
| Poussées revenues sous 10 mm | 20 / 23 | 23 / 23 | 28 / 28 |
| Intensité des poussées détectées (max de \|dh_w\|, plafond 0,30) | 0,25 | 0,25 | 0,27 |
| Poussées comptées par l'opérateur / perturbations détectées (par essai) | 8,0 / 4,6 | 6,8 / 4,6 | 6,6 / 5,6 |
| Dose estimée (rad) | 0,70 (0,19) | 0,74 (0,16) | 0,90 (0,11) |

**Lecture prudente.**
1. **Sans poussée**, l'ordre est net et identique dans les 5 blocs (3,0 à 3,4 mm contre 0,7 à 1,0 mm) ; `fntsm` et `fntsm_dob` : 0,1 mm d'écart, indiscernable. Temps de convergence très reproductibles (écarts-types 0,0 à 0,1 s) : 2,4 / 3,0 / 3,3 s.
2. **Pendant les poussées, en valeur absolue**, l'ordre moyen `fntsm_dob` < `fntsm` < `sans` se retrouve sur toutes les mesures : écart moyen 1,8 / 2,6 / 4,3 mm ; pic par poussée 4,2 / 5,7 / 9,7 mm ; poussées revenues sous 10 mm 28/28, 23/23, 20/23.
3. **Ce qui est établi** : `fntsm_dob` contre `sans` : meilleur dans 4 blocs sur 5 (écart moyen et maximum de la fenêtre), pic par poussée ≈ 3 écarts-types de la moyenne, 28/28 contre 20/23 revenues, **et alors que `fntsm_dob` a reçu la plus forte dose (0,90 contre 0,70 rad)**. `fntsm` contre `sans` : 4 blocs sur 5 en moyenne, 3 sur 5 au maximum, mais **du même ordre que l'écart de base** (moyenne 2,9 contre 0,8 mm ; maximum 7,0 contre 1,7 mm sans poussée) : meilleure précision de suivi, pas démonstration d'un meilleur rejet.
4. **Ce qui n'est pas établi** : `fntsm_dob` contre `fntsm` : meilleur dans 3 blocs sur 5 seulement (moyenne et maximum) ; écart moyen 1,8 contre 2,6 mm, pic par poussée 4,2 contre 5,7 mm (≈ 1,6 écart-type), poussées toutes revenues dans les deux cas. À dose égale (≈ 0,8 rad, droites sur 5 essais) : moyenne de la fenêtre ≈ 5,0 / 2,9 / 1,7 mm, maximum ≈ 14,5 / 9,9 / 6,8 mm ; l'erreur de `fntsm_dob` ne croît pas avec la dose (sur 0,79 à 1,06 rad seulement), celles de `fntsm` et `sans` croissent. Entre `fntsm_dob` et `fntsm`, l'écart pendant les poussées dépasse l'écart de base d'environ 1 mm : **indice cohérent avec un effet propre de l'observateur, trop faible pour le conclure** avec 5 blocs. **Le surcoût** (poussée moins sans poussée) **ne départage aucune configuration** (+1,3 à +1,8 mm en moyenne, +5,5 à +6,6 mm au maximum, écarts-types 4 à 6 mm).
5. **Cette série utilise des poussées modérées** (écart de la trace au pire de l'ordre de 20 mm). Piste non vérifiée : l'estimation de l'observateur est plafonnée à 0,30 rad/s (`d_max`), et l'intensité moyenne des poussées détectées est de 0,25 à 0,27 rad/s : beaucoup de poussées touchent le plafond, où la compensation est saturée. Conserver ce plafond ou le relever est un choix à discuter avec l'encadrant ; ne pas le changer pour « améliorer » ces chiffres.
6. **Incertitude et corrections.** Le pic par poussée de `sans` est passé de 12,8 à 9,7 mm quand trois de ses essais ont été refaits (et celui de `fntsm` de 6,1 à 5,7 mm) : l'incertitude due aux poussées à la main est de cet ordre. **Correction du 08/12 12:40** : ma première lecture (« `fntsm_dob` reste au plancher, +0,9 mm au maximum ») était un artefact du plancher de 9 mm de l'écart « ensuite » (mesuré dès la convergence au seuil de 10 mm) ; l'aperçu du matin (9,2 / 5,1 / 2,0 mm, poussées non contrôlées) surestimait l'effet des poussées.
7. **Biais de dose et d'opérateur.** `sans` a reçu le plus de poussées comptées (8,0 contre 6,8 et 6,6) mais n'en a vu détecter que 4,6 par essai (4,6 et 5,6 pour les autres) : poussées plus faibles, ou estimation moins sensible sans boucle interne (non vérifié). L'opérateur voit la configuration annoncée dans le terminal (et dans RViz avec `VIZ=1`) : l'essai **n'est pas en aveugle**. La dose n'est calculée que sur `dh_w` (une poussée longitudinale n'y figure pas) et plafonnée à 0,30 rad/s.
8. **Départs perturbés : 10 essais sur 30 à la première passe, 1 sur 30 à l'état final.** Chacun des 10 avait une perturbation ressentie **qui commence à 0,5 ou 0,6 s** et une convergence lente (4,2 à 5,5 s), les 20 autres aucune des deux. Cas détaillé : `loin10_pousse__sans__01` (4,2 s) contre `__03` (2,4 s), même écart de départ (100 / 100 mm), pic de **229 contre 158 mm**. Après reprise avec la consigne « à plus de 50 cm du robot avant le signal » : 0 sur 15 sans poussée ; avec poussées, 2 sur 15 (`…__sans__01`, `…__fntsm__05`) ; après une seconde reprise de ces deux, **`…__fntsm__05` est propre (3,1 s) mais `loin10_pousse__sans__01` est de nouveau perturbé (4,2 s, début à 0,6 s) : trois fois de suite (4,2 / 4,3 / 4,2 s) avec 2, 6 puis 8 poussées comptées**. Un contact de l'opérateur ne devrait pas se reproduire à l'identique : **cause non établie** (propre à cet essai : le premier du bloc 1 pour `sans`). Les trois versions sont gardées (`campagne_loin/depart_perturbe/`, `depart_perturbe_2/`, et l'essai courant). La fenêtre de perturbation (12 à 28 s) n'est pas concernée par construction ; cet essai reste dans les statistiques et reste signalé par la colonne « avant 6 s » (le retirer ne change pas les conclusions : sa fenêtre est 3,4 / 8,1 mm, dans la dispersion de `sans`).

**Commandes de la série** (un terminal par ligne ; dans le terminal du nœud, le script tient l'invite) :
```
# Terminal 1 : RViz (facultatif ; VIZ=1 ci-dessous)
python3 rviz_suivi.py --base 6 11
# Terminal 2 : la série. Remplacer le robot sur son repère à chaque invite.
source ~/projet_fntsm/env.sh; cd ~/projet_fntsm/src/tb3_fntsm/scripts
python3 obs_hl.py --valider loin10_fntsm_dob_a.csv                        # d'abord : l'estimateur colle-t-il à l'observateur réel ?
VIZ=1 KY=100 KPHI=15 FORME=huit TOURS=1 CASES="loin10 loin10_pousse" bash run_campagne.sh 5 campagne_loin     # 2 cas x 3 configs x 5 blocs = 30 essais, ~35 min
# souffleur (distance choisie à l'essai par paliers, en m ; dossier à part) :
VIZ=1 KY=100 KPHI=15 FORME=huit TOURS=1 DIST=2.0 CASES="loin10 loin10_souffle" bash run_campagne.sh 5 campagne_loin_souffle
# analyse de toute la série (convergence, écart ensuite, perturbations comptées, dose, surcoût par configuration)
python3 analyse_depart.py --dossier campagne_loin
python3 analyse_campagne.py campagne_loin                                  # statistiques générales (IC95, paires) : les cas loin10* y sont décrits
```
**Refaire les 10 essais à départ perturbé** (les fichiers sont gardés dans `depart_perturbe/` ; le script reprend et ne refait que les fichiers manquants ; `PAUSE=0` évite les 5 invites de bloc ; batterie > 11 V ; les essais refaits sont à un autre moment que leur bloc d'origine, à noter) :
```
cd ~/projet_fntsm/src/tb3_fntsm/scripts; mkdir -p campagne_loin/depart_perturbe
for f in loin10__fntsm__04 loin10__fntsm_dob__02 loin10_pousse__sans__01 loin10_pousse__sans__02 loin10_pousse__sans__05 \
         loin10_pousse__fntsm__03 loin10_pousse__fntsm__04 loin10_pousse__fntsm__05 loin10_pousse__fntsm_dob__03 loin10_pousse__fntsm_dob__05; do
  mv campagne_loin/$f.csv campagne_loin/depart_perturbe/
done
PAUSE=0 VIZ=1 KY=100 KPHI=15 FORME=huit TOURS=1 CASES="loin10 loin10_pousse" bash run_campagne.sh 5 campagne_loin
python3 analyse_depart.py --dossier campagne_loin
```
(`poussees.csv` reçoit une seconde ligne pour chaque essai refait ; l'analyse retient la dernière.)
**État au 08/12 13:12** : les 10 essais ont été refaits (les `mv` du premier lancement avaient répondu « No such file » : les fichiers étaient déjà rangés, les 10 originaux sont bien dans `depart_perturbe`), puis les 2 encore perturbés (rangés dans `depart_perturbe_2`) : **il reste 1 essai perturbé sur 30, `loin10_pousse__sans__01`, à l'identique pour les trois versions**. Le superposer pour voir si les trois départs sont identiques (indice d'une cause propre à cet essai plutôt qu'à l'opérateur) :
```
python3 analyse_depart.py campagne_loin/depart_perturbe/loin10_pousse__sans__01.csv campagne_loin/depart_perturbe_2/loin10_pousse__sans__01.csv campagne_loin/loin10_pousse__sans__01.csv --etiquettes essai1 essai2 essai3 --fig sans01.png
```
Pour regarder un essai à convergence lente : `python3 analyse_depart.py campagne_loin/loin10_pousse__sans__01.csv campagne_loin/loin10_pousse__sans__03.csv --etiquettes lent rapide --fig conv.png` (la courbe de gauche montre la distance au point de référence ; une remontée au-dessus de 10 mm après un premier passage explique une convergence tardive).
Pour essayer d'abord sans robot : `DRY=1 FORME=huit TOURS=1 CASES="loin10 loin10_pousse" bash run_campagne.sh 1 /tmp/essai` affiche les commandes ; **le jumeau (`jumeau.py`) ne simule pas le départ décalé** : les cas `loin10*` n'y figurent pas.
**Lecture** : `analyse_depart.py --dossier` donne, par (cas, configuration), la convergence, l'écart de la trace après convergence (moyenne et maximum, avec écart-type), le nombre de perturbations ressenties, la **dose** et le **surcoût** (`loin10_pousse` moins `loin10`, par configuration, puis par rad de dose). Ne conclure sur l'ordre des configurations que s'il est le même dans (presque) tous les blocs ; donner les écarts-types.
**Non testé sur le robot** : tout ce paragraphe (script, invites, comptage des poussées). Testé avec un faux nœud : enchaînement des invites, refus du cercle, refus d'un souffleur sans `DIST` ou à une autre distance dans le même dossier, reprise, fichiers `poussees.csv` et `souffleur_distance.txt`, signaux `POUSSER` / `STOP` recopiés dans le terminal.

---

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
| `charge` | ≈ 0,7 kg puis 1,5 kg (masses fixées au ruban adhésif, **centrées et au plus bas**, rien qui dépasse) | charge des moteurs, inertie |
| `tapis` | bande de tapis ou de tapis de yoga d'environ 0,5 × 0,3 m posée en travers du cercle, **bords scotchés et biseautés** pour éviter l'accrochage d'une roue | frottement variable, risque de glissement, une fois par tour |
| `seuil` | passe-câble ou règle plate de 3 à 5 mm, scotché en travers du cercle | choc physique, une fois par tour |
| `poussee` | poussée **manuelle** au même repère à chaque tour (voir ci-dessous) | force latérale brève, **non mesurée** : résultat indicatif |
| `souffle` | soufflerie fixe sur le côté du cercle, puissance réglée une fois, jet traversé **une fois par tour** (3 passages en tout ; version initiale, gardée) | **force** sur le châssis ; voir ci-dessous : l'odométrie la voit mal |
| `souffle_rafales` | **souffleur Makita DUB184 (18 V, batterie 5,0 Ah), de préférence sur un support** ; 11 rafales de 1 s, une toutes les 4 s dès 5 s, **signalées par le nœud** (voir ci-dessous) | **force** sur le châssis, **répétée pendant tout le parcours** (demande de l'encadrant) ; l'odométrie la voit mal |

Ne pas utiliser de pente : risque de chute du robot, câbles et sol à surveiller. Rester près du robot, main
disponible pour le `Ctrl+C`.

**Placement** (repère : x vers l'avant du robot, y vers sa gauche, origine au point de départ ; le centre du cercle
est en (0 ; 0,30) m, le quart de tour en (0,30 ; 0,30)) :
- `tapis` : bande de 0,5 m (selon y) × 0,3 m (selon x), **centrée en (0,30 ; 0,30)**, qu'on traverse environ 5 s à
  chaque tour ; bords scotchés à plat.
- `seuil` : réglette ou passe-câble de 3 à 5 mm, 0,25 m de long selon x, **centrée en (0,30 ; 0,30)**, perpendiculaire à la
  trajectoire.
- `charge` : masses au centre du robot, au plus bas, fixées. **0,7 kg reproduit le rapport de masse de l'article**
  (charge de 3 kg sur une plateforme que l'on peut estimer à 4,5 kg, soit m̂ = 1,67 : +67 %) pour un Burger d'environ
  1 kg (fiche constructeur, à peser si possible). Une bouteille d'eau de 75 cl pleine ≈ 0,8 kg ; 1,5 kg pour un essai plus sévère.

**Cas `poussee` (si la soufflerie n'est pas possible).** Une poussée à la main n'est ni mesurée ni identique d'un
essai à l'autre : elle ne permet **pas** de statistique rigoureuse, seulement une **démonstration qualitative** de
robustesse face à une perturbation physique réelle. Pour la rendre aussi reproductible que possible :
- pousser **latéralement**, au **même repère** (point (0,30 ; 0,30)), à **chaque tour**, avec le même geste (≈ 1 s, force
  modérée) et le même objet (le plat d'une règle) ; une seule personne pousse, toujours la même ;
- **mains loin des roues et du télémètre** ; le robot va à 0,12 m/s ;
- mesurer l'écart au sol (`SOL=1`) et, si possible, filmer du dessus ; noter « faible / moyenne / forte » pour chaque
  poussée ;
- 3 répétitions × `sans`, `fntsm`, `fntsm_dob` : `SOL=1 CASES="poussee" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 3 campagne_poussee` ;
- **à écrire comme tel dans le rapport** : démonstration, pas mesure. Une version reproductible serait un poids tracté
  par un fil passant sur une poulie (force constante connue), à envisager si le temps le permet.

**Cas `souffle` (soufflerie) : à traiter à part.** Un jet d'air est une **force** sur le châssis, pas un gain ou
un biais d'actionneur. Les roues résistent à la force latérale par adhérence : les encodeurs voient peu de chose, alors
que la trajectoire réelle dévie (glissement). Notre commande (et l'observateur) ne s'appuient que sur les roues :
**ils ne peuvent pas compenser ce que les encodeurs ne voient pas**. L'essai est donc intéressant (il teste la limite),
mais **sans vérité terrain il ne conclut rien** : prévoir la mesure au sol (`SOL=1`) et, mieux, une **vidéo du dessus**.
- **Reproductibilité** : soufflerie fixe (même position, même angle, même réglage de puissance, notés), perpendiculaire
  à la trajectoire, centrée sur le point (0,30 ; 0,30) ; le robot traverse le jet une fois par tour, comme le tapis.
- **Quantifier la perturbation** : vitesse du vent au niveau du robot (anémomètre) et, à défaut, la **force** sur le
  robot, mesurée avec un peson ou une balance de cuisine (robot à l'arrêt, retenu par un fil). Ordre de grandeur :
  ≈ 0,4 N à 5 m/s, ≈ 1,6 N à 10 m/s sur 0,03 m² ; l'adhérence des roues retient environ 5 N.
- **Sécurité** : commencer à **faible puissance**, augmenter par paliers ; arrêter si le robot glisse de plus de
  quelques centimètres ou menace de basculer ; protection auditive ; câble d'alimentation hors de la trajectoire ;
  personne dans l'axe du jet.
- **Plan** : essai à blanc à faible puissance (1 essai), puis 3 répétitions × `sans`, `fntsm`, `fntsm_dob` au réglage retenu.

**Cas `souffle_rafales` : souffleur Makita 18 V (batterie 5,0 Ah) tenu à la main, plusieurs rafales par parcours.**
Choix du 03/12 : la perturbation physique est un grand souffleur à batterie Makita, et l'encadrant demande qu'elle soit appliquée
**de nombreuses fois** au cours d'un parcours, pas une seule. Une personne tient donc le souffleur et souffle sur le robot à des
instants **imposés par le nœud**, pour que chaque essai ait les mêmes rafales :
- **Le souffleur : Makita DUB184** (étiquette photographiée le 03/12 : 18 V, 13,0 m³/min, batterie de l'étiquette `BL1830B` ; la batterie utilisée est une 5,0 Ah, qui ne change que l'autonomie). Fiche constructeur (DUB184Z, [Makita NZ](https://www.makita.co.nz/products/model/DUB184Z)) :
  débit d'air 13,0 m³/min au maximum, **vitesse de l'air 187 km/h au maximum (≈ 52 m/s)**, **force de soufflage 11 N au maximum**, gâchette à vitesse variable avec verrouillage (0 à 18 000 tr/min à vide), 2,4 kg sans batterie (≈ 3,0 kg avec), 96 dB(A). Buse non précisée (plate ou ronde selon l'embout).
- **Force sur le robot : estimation par un modèle de jet turbulent rond (ordre de grandeur, ± 50 %)**, 11 N à la buse, robot vu de côté (0,14 × 0,19 m), buse horizontale :

| Distance | 0,5 m | 1,0 m | 1,5 m | 2,0 m | 2,5 m | 3,0 m | 4,0 m |
|---|---|---|---|---|---|---|---|
| Jet centré sur le robot (N) | 10,9 | 8,0 | 5,0 | 3,2 | 2,2 | 1,6 | 0,9 |
| Jet 10 cm trop haut (N) | 4,7 | 4,1 | 3,1 | 2,3 | 1,7 | 1,3 | 0,8 |
| Jet 20 cm trop haut (N) | 0,0 | 0,2 | 0,7 | 0,9 | 0,9 | 0,8 | 0,6 |
| Jet plus large (buse plate) (N) | 10,2 | 5,7 | 3,1 | 1,9 | 1,2 | 0,9 | 0,5 |

  **Seuils du robot** (≈ 1 kg) : glissement de 4,9 à 8,8 N (adhérence de 0,5 à 0,9), basculement vers 7,8 N si la poussée s'applique à 10 cm du sol. **À moins de 1,5 m et à pleine puissance, le souffleur fait glisser, voire basculer, le robot ;
  à 2 à 3 m (1,6 à 3,2 N), la poussée est sous le seuil de glissement** : perturbation « douce », que les roues retiennent en grande partie.
- **Conséquences pour le protocole.** (i) **Distance** : commencer à **3 m**, puis 2,5 m et 2 m, **jamais moins de 1,5 m** ; **gâchette enfoncée à fond** (jamais à moitié : la vitesse intermédiaire n'est pas reproductible ; le verrou ne sert que pour mesurer la force en continu), et régler la force par la distance (repères mesurés au sol) ; batterie bien chargée, de même niveau d'un essai à l'autre. La turbine met un temps à monter en régime et à retomber : une rafale de 1 s n'est pas un créneau, à noter.
  (ii) **Hauteur du jet** : 10 cm trop haut retire 28 % de la force à 2 m, 20 cm en retirent 72 % ; **poser le souffleur sur un support** (tabouret, cale), horizontal, l'axe du jet à environ 10 cm du sol, la personne ne faisant que le pivoter vers le robot et appuyer à fond sur la gâchette au top du nœud, plutôt que le tenir à bout de bras. (Un souffleur fixe, visé sur le centre du cercle, ne convient pas : à 2,5 m le jet n'est large que d'une trentaine de centimètres de part et d'autre de son axe, et la force serait trois fois plus faible quand le robot est sur le côté du cercle.)
  (iii) **Mesurer la force** : pendule (masse de 1 kg portant une plaque de 14 × 19 cm, suspendue à 1 m ; `F = m g tan θ`) ou balance de cuisine avec une plaque, à la distance utilisée.
- **Le point critique : ce que le robot ne voit pas.** Une force latérale est reprise par l'adhérence des roues : les codeurs voient peu de chose, donc `/odom`, la trace rouge de RViz (elle vient de `/odom`) et l'erreur loggée **sous-estiment** la déviation réelle, et la commande ne corrige que ce qu'elle mesure.
  Dans cette phase, le plancher de l'erreur n'est plus le réglage de la boucle (voir « Peut-on encore réduire l'erreur ? », étape 9) mais **la mesure**. Il faut donc une **vérité terrain**, sans quoi tous les essais au souffleur paraîtraient bons :
  (a) un **feutre léger** fixé sous le robot, au centre, qui trace sur une feuille scotchée au sol ; (b) une **vidéo du dessus** (smartphone sur trépied) avec la trajectoire de référence en ruban ; (c) l'**écart de fermeture au sol** (`SOL=1`, protocole plus bas).
- **Horaire** : `pert_cue:=true -p pert_t0:=5.0 -p pert_t1:=1000.0 -p pert_period:=4.0 -p pert_on:=1.0` (donné par `run_campagne.sh` pour le
  cas `souffle_rafales`) : 11 rafales de 1 s, à 5 s, 9 s, … 45 s de suivi (**15** rafales, jusqu'à 61 s, sur le huit : `FORME=huit`, étape 9). En mode repère le nœud **n'applique rien** à la commande
  (vérifié : log identique à celui d'un essai nominal) ; il écrit dans son terminal `SOUFFLER : rafale k` au début de chaque
  rafale (dans une campagne, `run_campagne.sh` le recopie dans son terminal, avec un bip, depuis le 04/12), et `rviz_suivi.py` allume l'anneau orange autour du robot et écrit `SOUFFLER_MAINTENANT`.
- **Geste, à fixer et à noter** : une seule personne, toujours la même, debout sur un **repère au sol** hors du cercle ; buse
  dirigée vers le robot, même distance et même angle à chaque rafale ; le souffleur n'est allumé que pendant la rafale ; même
  réglage (gâchette enfoncée à fond) et batterie chargée (le débit baisse avec la charge). Modèle : **DUB184** (voir plus haut).
- **Quantifier** : vitesse de l'air au niveau du robot (anémomètre) ou force sur le robot (peson, robot retenu à l'arrêt par un fil), à la
  distance utilisée.
- **Sécurité** : **deux personnes** (l'une souffle, l'autre garde la main sur le `Ctrl+C` du nœud) ; jamais la buse vers une personne ;
  commencer à **faible vitesse** et augmenter par paliers ; arrêter si le robot glisse de plus de quelques centimètres ou menace de
  basculer ; protection auditive ; rien de léger sur le parcours (le jet disperse papier et ruban).
- **Mesure** : l'odométrie voit mal une force latérale (voir `souffle`) : `SOL=1` et, mieux, une vidéo du dessus. L'analyse (`analyse_campagne.py`)
  donne l'erreur loggée et la déviation de vitesse **dans les rafales** ; à lire avec prudence.
- **Essai à blanc réel (03/12, cercle, FNTSM + observateur, 100 / 15, personne ne souffle) : réussi.** Le nœud a signalé les 11 rafales (`SOUFFLER : rafale 1` … `11`, à 5, 9, … 45 s de suivi,
  à ±0,1 s près) sans rien appliquer à la commande ; l'anneau orange et le texte s'affichent dans RViz ; `/odom` n'a pas gelé ; erreur moyenne 1,0 mm, max 19,3 mm. Ce maximum est le **démarrage** (le robot part de l'arrêt
  alors que la référence avance déjà) : le jumeau donne 23 à 26 mm à t = 0,3 s et au plus 4,4 mm ensuite. Le nœud était lancé avec **toutes** les options (`$CERCLE2 $AVEC $BLANC`), sans le piège décrit plus haut.
- **Plan** (détail et commandes : « Séquence Makita pas à pas » plus bas) : un essai à blanc à faible vitesse **avec le souffleur** (distance et angle fixés), puis 3 répétitions × `sans`, `fntsm`, `fntsm_dob`. **Aux gains 100 / 15** (série de référence pour les perturbations répétées ; ne comparer qu'à gains égaux) :
  `TOURS=1 KY=100 KPHI=15 SOL=1 CASES="souffle_rafales" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 5 campagne_souffle` (un seul tour, 15 essais ; avec `FORME=huit` pour le huit).
- **Rafales logicielles correspondantes** (même horaire, appliquées à la commande, pour comparer) : cas `chocs_w` et `rafales_w` (étape 9).

**Consigne du 04/12 : le robot ne fait qu'un seul tour par essai** (un tour du cercle, ou un seul huit). `run_campagne.sh` a pour cela l'option `TOURS=1` (15,7 s au cercle, 31,4 s au huit ; défaut inchangé : 3 tours / 2 huits ; un dossier = un nombre de tours, le script refuse de les mélanger). Conséquence sur les rafales (1 s toutes les 4 s à partir de 5 s) : **cercle : 3 rafales** (5, 9, 13 s ; seules 2 laissent assez de temps pour juger le retour, la 3e est trop près de la fin), **huit : 7 rafales** (5, 9, …, 29 s ; 6 comptées pour le retour). Pour compenser le petit nombre de rafales par essai, **5 blocs au lieu de 3** (15 essais). Autre conséquence : l'écart de fermeture au sol (`SOL=1`) s'accumule sur un seul tour, il sera 3 fois plus petit qu'avec 3 tours : à quelques millimètres, il approche la précision du ruban. Le **feutre sous le robot** ou la **vidéo du dessus** deviennent donc plus utiles. Pour le souffleur, le **huit** (7 rafales sur un seul passage) est le meilleur compromis ; le cercle d'un tour sert de second essai.

**La liaison avec le robot doit être bonne à l'endroit de l'essai (04/12).** Le premier pilote avec le souffleur a été arrêté par la sécurité du nœud (« `/odom` figé depuis 1,0 s », à t = 1,1 s de suivi, **avant** la première rafale) : le robot avait été éloigné du PC (le souffleur fait 96 dB). `ros2 topic hz /odom` donnait alors **9,5 à 14,9 Hz** en moyenne et des intervalles jusqu'à **0,9 puis 1,4 s**, contre 19,8 à 20,0 Hz et 38 à 69 ms près du PC ; la batterie (11,63 V, 63 %) n'était pas en cause. **Rappel : l'ordre d'arrêt part par le même Wi-Fi.** Un robot éloigné peut donc aussi s'arrêter en retard : on ne lance aucun essai de suivi sur une liaison dégradée.
- **Contrôle avant chaque essai** : `python3 verif_lien.py` (6 s, ne commande rien) mesure la cadence de `/odom` et le plus long intervalle : **feu vert si ≥ 18 Hz et ≤ 0,15 s** (code de sortie 0 ; 1 = liaison insuffisante ; 2 = mesure impossible). `run_campagne.sh` l'appelle **avant chaque essai** (`LIEN=0` pour s'en passer) : si la liaison est insuffisante, il demande de rapprocher le robot (ou le PC, ou le point d'accès) puis de refaire la mesure avec Entrée ; l'essai ne part que sur une liaison bonne. On peut ainsi éloigner ou rapprocher le robot à volonté, le contrôle dit où c'est possible. Pour un essai lancé à la main (`tracking_node.py`), lancer `verif_lien.py` juste avant. *Testé hors ROS (logique de la mesure, enchaînement dans le script avec un faux `verif_lien.py`) ; la partie ROS (abonnement à `/odom`, même QoS que le nœud) n'est pas encore essayée sur le robot.*
- **Pour étendre la zone utilisable** (non réglable depuis ici, dépend de l'installation du labo) : rapprocher le point d'accès ou une rallonge Wi-Fi de la zone, ou rapprocher le PC ; faire les mesures au pendule et le test de glissement à l'arrêt n'exige aucune liaison.

**Séquence Makita pas à pas (04/12).** Raccourcis : voir étape 9. Dans chaque terminal : `source ~/projet_fntsm/env.sh` puis `cd ~/projet_fntsm/src/tb3_fntsm/scripts`. Le robot est lancé comme d'habitude (`ros2 launch turtlebot3_bringup robot.launch.py`).

*Correction du 04/12 (`run_campagne.sh`).* Dans la campagne, le nœud écrit dans un fichier : le signal « SOUFFLER : rafale k » **n'apparaissait pas** à l'écran. Le script le recopie maintenant dans le terminal de la campagne, **avec un bip**, pour le seul cas `souffle_rafales` (testé avec un nœud factice : 4 signaux affichés, arrêt par Ctrl+C propre, aucun processus laissé). Option `VIZ=1` : le nœud publie en plus pour RViz (`rviz_suivi.py` dans un autre terminal : anneau orange « SOUFFLER MAINTENANT ») ; **non testé sur 9 essais d'affilée** : si RViz ne suit pas un essai, ce n'est pas bloquant, le signal du terminal suffit.

1. **Vérifier la campagne sans robot** : `DRY=1 TOURS=1 FORME=huit KY=100 KPHI=15 SOL=1 CASES="souffle_rafales" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 5 campagne_dry` doit afficher 15 commandes avec `pert_cue:=true` et `duration:=31.4` ; puis `rm -r campagne_dry`.
2. **Zone et repères (≈ 10 min)** : zone libre de 1,2 × 1,2 m (cercle) ; au ruban : les deux roues du robot au départ ; **le centre du cercle** (à 30 cm à gauche du robot au départ) ; sur la droite perpendiculaire à la direction de départ, passant par ce centre, des repères à **3,0 m, 2,5 m et 2,0 m** du centre (là où se tient la buse). **Pour le huit, le « centre » est le croisement (le point de départ)** et la buse se place en face du croisement, **dans l'axe perpendiculaire à la ligne qui joint les deux boucles** (côté étroit du huit) : la distance au robot ne varie alors que de ± 0,2 m au lieu de ± 0,4 m (la force, d'environ ± 15 % au lieu de ± 25 % à 3 m). RViz ne dessine **aucune** perturbation d'avance : une pastille orange n'apparaît qu'à l'endroit où le robot a ressenti une perturbation. Rien de léger sur le sol ni sur le parcours, câbles hors zone, personne dans l'axe du jet. **Matériel** : DUB184 + batterie 5,0 Ah chargée (noter le niveau), tabouret ou cale de 10 cm de haut pour poser le souffleur, protection auditive (96 dB(A)), mètre ruban, feutre, smartphone (chrono ou vidéo), une feuille de notes (liste plus bas).
3. **Force à chaque distance, robot absent (≈ 15 min)** : pendule = masse de 1 kg portant une plaque rigide de 14 × 19 cm (carton fort), suspendue à **1 m** par deux fils, la plaque au niveau de l'axe du jet. Gâchette à fond (verrou si besoin pour tenir 5 s), lire le **déplacement horizontal x** de la plaque : `F = m g x / √(L² − x²)` avec L = 1 m.

   | x (cm) | 5 | 10 | 15 | 16 | 20 | 22 | 25 | 31 | 40 |
   |---|---|---|---|---|---|---|---|---|---|
   | F (N) | 0,5 | 1,0 | 1,5 | 1,6 | 2,0 | 2,2 | 2,5 | 3,2 | 4,3 |

   Le modèle prévoit environ **1,6 N à 3,0 m (x ≈ 16 cm), 2,2 N à 2,5 m (x ≈ 22 cm), 3,2 N à 2,0 m (x ≈ 31 cm)**, à ± 50 %. Noter la force **mesurée** : c'est elle qui va dans le rapport, pas le modèle.
4. **Test de glissement à l'arrêt, robot placé au centre du cercle, moteurs alimentés (bringup lancé, aucun nœud de suivi) (≈ 10 min)** : marquer les roues, souffler 2 s à fond depuis 3,0 m ; mesurer le déplacement et la rotation ; recommencer à 2,5 m puis 2,0 m (**jamais en dessous de 1,5 m**). On retient la distance à laquelle l'effet est **visible sur la trace mais le robot ne glisse que de quelques centimètres** ; si le robot ne bouge pas du tout, c'est un résultat : à cette distance, les roues retiennent la force.
5. **Essai pilote en situation (≈ 15 min)** (liaison validée par `python3 verif_lien.py`) : un cercle, FNTSM + observateur, à la distance retenue. Terminal 1 : `python3 rviz_suivi.py --depart`. Terminal 2 :
   ```bash
   python3 tracking_node.py --ros-args $CERCLE2 $AVEC $BLANC -p duration:=15.7 -p log_path:=souffle_pilote_3m.csv $VIZ     # UN tour ; nommer le log avec la distance
   # (huit, un seul passage : $HUIT2 ... -p duration:=31.4)
   ```
   **Variante recommandée : le même pilote par le script de campagne** (il donne le bip, demande l'écart au sol et répète donc exactement ce que fera la campagne ; un dossier par distance) :
   ```bash
   TOURS=1 FORME=huit KY=100 KPHI=15 SOL=1 VIZ=1 CASES="souffle_rafales" CONFIGS="fntsm_dob" bash run_campagne.sh 1 pilote_huit_3m
   ```
   (`rviz_suivi.py` sans `--depart` dans le terminal 1 si `VIZ=1` ; le robot part dès l'Entrée du script.)
   Deux personnes : **A** une main sur le `Ctrl+C` du terminal 2 ; **B** à côté du souffleur posé sur le support, qui le pivote vers le **robot** (pas vers le centre du cercle) et appuie à fond sur la gâchette **pendant 1 s à chaque signal** (terminal : `SOUFFLER : rafale k` avec bip ; **RViz n'affiche pas l'horaire**, sauf option `--signal-souffleur`). Entrée dans le terminal 1 quand le cadre PRET s'affiche. Ensuite : `python3 analyse_retour.py souffle_pilote_3m.csv` (écart de la trace, retour sur la ligne) et mesure de l'écart au sol (étape suivante). **Arrêter si** le robot glisse de plus de ≈ 5 cm, se soulève ou penche.
6. **Campagne, un seul tour** (5 blocs × `sans` / `fntsm` / `fntsm_dob` = 15 essais ; huit : ≈ 47 s par essai, environ 25 min avec les mesures ; cercle : ≈ 31 s) :
   ```bash
   # le huit (un seul passage, 7 rafales), à faire en premier :
   TOURS=1 FORME=huit KY=100 KPHI=15 SOL=1 VIZ=1 CASES="souffle_rafales" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 5 campagne_souffle_huit
   # le cercle (un seul tour, 3 rafales) :
   TOURS=1 KY=100 KPHI=15 SOL=1 VIZ=1 CASES="souffle_rafales" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 5 campagne_souffle
   # option : le gain externe plus fort face à la même force (3 essais, FNTSM + observateur seul) :
   TOURS=1 FORME=huit KY=150 KPHI=20 SOL=1 VIZ=1 CASES="souffle_rafales" CONFIGS="fntsm_dob" bash run_campagne.sh 3 campagne_souffle_huit_g150
   ```
   (`VIZ=1` seulement si `python3 rviz_suivi.py` tourne dans le terminal 1 ; sinon l'omettre.) Le script demande, **avant chaque bloc**, de vérifier la zone ; **pendant** l'essai il affiche `>>> SOUFFLER : rafale k` avec un bip ; **après** chaque essai il demande « Écart au sol en mm » (voir plus bas), puis « Replacer le robot sur son repère » : ne rien faire de plus, **appuyer sur Entrée seulement quand le robot est replacé et que B est prêt**. Ne rien lancer d'autre sur le PC pendant la campagne. Un dossier ne mélange ni les formes, ni les gains, ni les nombres de tours.
7. **Si une rafale est manquée ou très en retard (plus de 0,5 s)** : le noter sur la feuille (numéro de l'essai et de la rafale) ; **plus de 2 rafales manquées dans un essai : le refaire** (relancer la même commande, les essais finis sont conservés). Décision prise **avant** de voir le résultat, jamais après.
8. **Analyse** :
   ```bash
   python3 analyse_campagne.py campagne_souffle_huit --fig ../../docs/figures/fig_souffle_huit > campagne_souffle_huit/analyse.txt
   python3 analyse_campagne.py campagne_souffle --fig ../../docs/figures/fig_souffle > campagne_souffle/analyse.txt
   python3 analyse_retour.py campagne_souffle_huit/souffle_rafales__fntsm_dob__0{1,2,3,4,5}.csv --sans-tableau
   # souffleur tenu à la main : les instants NE suivent PAS le signal ; avec observateur, calculer sur ce que le robot a RESSENTI :
   python3 analyse_retour.py souffle_pilote.csv --ressenti --fig ressenti.png
   cat campagne_souffle_huit/ecarts_sol.csv campagne_souffle_huit/odom_final.csv
   ```
   **Ce que l'on peut dire et ce que l'on ne peut pas** : l'erreur loggée et la trace viennent de `/odom` ; une force reprise par l'adhérence des roues n'y apparaît pas. Les moyennes du tableau mesurent donc **ce que le robot croit**, et `ecarts_sol.csv` (position d'arrêt au sol, ruban) **ce qui s'est vraiment passé** : l'écart entre les deux est le glissement cumulé. Un souffleur sans effet visible dans `/odom` **n'est pas** un souffleur sans effet sur le robot. L'instant réel de chaque rafale n'est pas enregistré (le log ne contient que l'horaire) : à ≈ 0,3 s près derrière le signal, et la montée en régime de la turbine s'ajoute.
9. **Feuille de notes** (une ligne par essai) : heure ; essai (cas / config / bloc, donnés par le script) ; distance buse – centre du cercle ; hauteur de l'axe du jet ; **force mesurée à cette distance (N)** ; niveau de batterie du Makita au début et à la fin ; personne qui souffle ; rafales manquées ou en retard (numéros) ; glissement visible (oui / non, cm) ; robot soulevé ou penché ; écart au sol (mm, saisi dans le script) ; incident.
10. **Sécurité** : deux personnes ; protection auditive ; buse jamais dirigée vers une personne ; **jamais à moins de 1,5 m** du robot ; batterie du Makita retirée pour toute manipulation du réglage ou du support ; `Ctrl+C` à portée pendant tout l'essai ; ne jamais soulever ni déplacer le robot pendant un essai.

**Pilote du 05/12 à 3 m (huit, un passage, FNTSM + observateur, près du PC, liaison propre à 20,0 Hz)** : pic d'écart de la trace de 0,9 à 2,5 mm
par rafale, écart moyen 0,7 mm, agitation de `w` 0,014 ; pas d'`ecarts_sol.csv` (réponse laissée vide : rien à mesurer). **Ce n'est pas une
panne de mesure, c'est physiquement attendu** : à 3 m la force est d'environ 1,6 N, très au-dessous du seuil de glissement du robot
(4,9 à 8,8 N pour 1 kg) ; les roues retiennent le robot et `/odom` ne voit rien. Le test de glissement à l'arrêt (point 4) donne la distance utile.

**Aléatoire et indépendant (remarque du 05/12).** Une commande robuste ne doit pas « savoir » quand la perturbation arrive : **le nœud
ne connaît jamais l'horaire** (`pert_cue` ne fait qu'afficher le signal à la personne qui souffle ; rien n'est appliqué à la commande).
L'horaire régulier (1 s toutes les 4 s dès 5 s) est une commodité de mesure : il permet de comparer le retour sur la ligne d'un essai à
l'autre. Les deux modes d'application que l'on peut demander : **par rafales** (déjà en place) et **en continu** (le souffleur tenu
sur toute la durée : `pert_period:=0`, déjà prévu dans le nœud pour les perturbations logicielles ; **le cas `souffle_continu` du script de campagne n'est
pas encore écrit**). **Pas encore écrit non plus** : un horaire aléatoire à graine fixe (instants, durées, amplitudes tirés au hasard,
la même graine pour les trois configurations, horaire enregistré pour l'analyse). À décider après le choix de la distance.

**Mesure directe : smartphone au-dessus de la zone (05/12).** *Pourquoi pas RViz seul* : RViz affiche les mêmes données que le log, c'est-à-dire
`/odom`, donc l'odométrie ; si les roues retiennent la force, RViz montre le robot sur la ligne alors qu'il a bougé. Il faut un témoin
extérieur au robot : la caméra. (RViz reste utile pour **voir** l'essai et le signal de rafale, mais il n'est pas une mesure.)

*Montage.*
- Smartphone **fixé au-dessus de la zone**, objectif vers le bas : trépied haut, perche, étagère ou plafond ; **hauteur de 2,2 m au moins** (le huit
  mesure 0,8 × 0,4 m, plus les 4 repères et le robot) ; vertical (niveau du téléphone, ou ficelle à plomb) ; **rien ne doit bouger pendant les essais**.
- Réglages : **objectif principal ×1** (pas le grand-angle : distorsion), 1080p, 30 images/s, paysage ; **verrouiller la mise au point et
  l'exposition** (appui long sur l'écran) ; pas de zoom ; mode avion ; assez de batterie et de stockage (≈ 40 s d'essai + 4 s de marge ≈ 100 Mo).
- **4 repères** au sol aux coins d'un rectangle **L × H** mesuré au mètre ruban (**1,2 × 0,8 m** par défaut ; le rectangle doit entourer tout le parcours) :
  croix de ruban blanc sur fond sombre, ou pastilles. **Les repères doivent être à la même hauteur que les pastilles du robot** : poser chaque
  repère sur un carton ou une boîte dont le dessus est à la hauteur du dessus de la plaque du robot (la mesurer). Sinon l'erreur de parallaxe
  vaut à peu près `distance au centre du cadre × écart de hauteur / hauteur de la caméra` : 0,6 m × 0,15 m / 2,2 m ≈ **4 cm au bord du cadre**,
  soit plus que ce que l'on veut mesurer.
- **2 pastilles** de couleurs vives et **très différentes** (vert fluo et rose / magenta ; pas de rouge ni d'orange, trop près des autres éléments), rondes, Ø ≈ 2 cm, collées
  sur la plaque supérieure **sur l'axe longitudinal** du robot, à **± 6 cm de l'axe des roues** (symétriques à ± 5 mm : le milieu des deux pastilles est le point que suit
  l'odométrie). Pastille **avant** = celle que l'on cliquera en premier. Aucun autre objet de ces deux couleurs dans le cadre.
- Fond **uni et mat**, éclairage uniforme (pas de reflet, pas d'ombre mobile). Souffleur et personnes **hors du cadre**.

*Pour chaque essai.* (1) robot sur son repère ; (2) **lancer l'enregistrement, robot immobile**, au moins 2 s avant le départ ; (3) lancer l'essai (Entrée du script) ;
(4) **ne pas arrêter l'enregistrement avant l'arrêt complet du robot** + 2 s ; (5) nommer la vidéo comme l'essai (`souffle_rafales__fntsm_dob__01.mp4`) et la copier dans le dossier des scripts
(câble, clé USB, partage de fichiers). **Chaque séance commence par un essai témoin** : même essai, même montage, **sans souffler** (le signal `pert_cue` est affiché mais personne
ne souffle) ; son écart « réel − odométrie » est le **bruit de mesure** (pastilles, parallaxe résiduelle, caméra) : un pic réel du même ordre que le témoin = pas d'effet mesurable.

*Dépouillement.* Vérifier `python3 -c "import cv2; print(cv2.__version__)"` (paquet `python3-opencv`) ; s'il manque, me le dire avant d'installer quoi que ce soit.
```bash
python3 analyse_video.py temoin.mp4 temoin.csv --rect 1.2 0.8 --fig temoin_video.png
python3 analyse_video.py souffle.mp4 pilote_huit_2m5/souffle_rafales__fntsm_dob__01.csv --rect 1.2 0.8 --fig souffle_video.png --sortie souffle_alignee.csv
```
Une fenêtre s'ouvre sur la première image : cliquer les **4 repères dans le sens inverse des aiguilles d'une montre, le premier côté étant L** (1,2 m), puis la **pastille avant**,
puis la **pastille arrière** (au centre de chacune) ; Entrée pour valider, Échap pour recommencer. Sans écran : `--pixels "u1,v1;u2,v2;u3,v3;u4,v4" --pastilles "uav,vav;uar,var"`.
Options : `--t0 5.0 --periode 4.0 --duree-choc 1.0 --seuil 10` (horaire des rafales, comme `analyse_retour.py`), `--echelle` (ajuste aussi l'échelle : si elle s'écarte de 1,00 de plus de 2 %, la hauteur des repères
ou les dimensions L × H sont à revoir), `--cadre N` (image de calibration, robot au repos), `--tol-couleur`.
Le script : suit les deux pastilles (centre au sous-pixel), convertit en mètres par l'homographie des 4 repères, **cale la vidéo sur le log** (début du mouvement, puis affinage à
quelques ms sur la fenêtre d'avant la première rafale, où l'odométrie fait foi), puis donne **par rafale** : le pic réel d'écart de la trace à la trajectoire, le pic odométrique,
l'écart maximal réel − odométrie (**ce que les roues ne voient pas**), la rotation parasite du robot, l'écart 0,5 s avant la rafale suivante et le temps de retour (même définition qu'`analyse_retour.py`) ;
la figure montre les deux trajectoires et les deux écarts avec les bandes de rafales. Si le résidu d'alignement dépasse 4 mm, il l'écrit et dit quoi vérifier ; il corrige tout seul un mauvais ordre de clics.

*Ce qui a été testé, et ce qui ne l'a pas été.* Testé sur des **vidéos synthétiques** (huit, caméra en perspective, deux pastilles de synthèse, glissement latéral de 18 mm que l'odométrie ne voit pas) :
pics réels de 17,5 à 18,1 mm pour 18 mm vrais, bruit de mesure 0,4 mm, essai témoin 0,3 à 0,6 mm, décalage de temps retrouvé à 2 ms près, quatre ordres de clics corrigés,
messages d'erreur (vidéo qui démarre en mouvement, pastille introuvable, pas d'écran). **Pas encore essayé sur une vraie vidéo** : l'éclairage, les couleurs réelles des pastilles, la fréquence variable des images
d'un smartphone et l'obturateur à balayage peuvent dégrader la mesure ; l'essai témoin sert à le savoir. Limite de principe : l'alignement suppose que l'odométrie est juste avant la première rafale (5 s) ;
la mesure donne l'écart au sol **par rapport à la trajectoire de référence ancrée sur la pose de départ** (`anchor:=robot`).

**Mesure de vérité terrain, sans caméra** (3 tours exacts : le robot revient à son point de départ) :
1. Avant le premier essai, **marquer au ruban adhésif** la position des deux roues au départ.
2. Lancer avec `SOL=1` : après **chaque** essai, le script demande l'écart au sol. Mesurer au ruban l'écart entre le
   repère et la position d'arrêt de chaque roue, saisir la **moyenne en mm** (virgule ou point ; vide = non mesuré),
   puis **replacer le robot sur le repère** et appuyer sur Entrée. Les valeurs sont écrites dans `ecarts_sol.csv`.
3. `run_campagne.sh` lit lui-même la pose finale `/odom` après l'arrêt (`odom_final.csv`) ; l'analyse en tire
   l'écart de fermeture **odométrique**. **La différence entre l'écart au sol et l'écart odométrique est le
   glissement cumulé** que ni l'odométrie ni nos commandes ne voient.
   *(La lecture de la pose finale par `ros2 topic echo` n'a pas pu être testée hors du robot : si `odom_final.csv`
   n'est pas écrit, utiliser `python3 odom_sol.py <log> --ros` comme à l'étape 4.)*

**Caméra (smartphone au-dessus de la zone) : c'est la mesure retenue pour le souffleur** (05/12). Un marqueur de couleur sur le robot,
suivi image par image avec OpenCV, donne la trajectoire réelle à quelques millimètres, donc la vraie erreur de suivi, rafale par
rafale. Script `analyse_video.py` et montage : voir « Mesure directe : smartphone au-dessus de la zone » à la fin de la
« Séquence Makita pas à pas ».

**Plan et commandes** (3 répétitions × 3 configurations = 9 essais par perturbation, environ 15 min chacune avec les
mesures) :
```bash
# 1. mettre en place la perturbation (par exemple le tapis) et marquer le départ, puis :
SOL=1 CASES="tapis" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 3 campagne_tapis
# 2. analyse :
python3 analyse_campagne.py campagne_tapis --fig ../../docs/figures/fig_campagne_tapis > campagne_tapis/analyse.txt
```
Faire d'abord **un essai à blanc** sans perturbation (`nominal`, ruban en place) pour vérifier le protocole de mesure.
Pour `charge` et `seuil`, remplacer `tapis` par le nom du cas. **Résultat à rapporter honnêtement, même nul** :
« la charge de 0,7 kg ne dégrade pas le suivi de plus de x mm » est une conclusion valable.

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

### Campagne d'essais répétés, phase 1 (robot réel, 60 essais, 5 blocs)

Quatre cas × trois configurations × 5 blocs, ordre aléatoire dans chaque bloc ; blocs 1 et début du 2 le 13/11, la suite
les 17 et 19/11. Valeurs : moyenne ± IC95 de la moyenne (Student, n = 5), tirées de `analyse_finale.txt`.

| Cas | Config. | Déviation de vitesse (rad/s ou m/s) | Erreur loggée (mm) | Erreur corrigée de 40 ms (mm) |
|---|---|---|---|---|
| nominal | sans | — | 6,9 ± 1,9 | 7,3 ± 1,4 |
| | FNTSM | — | 2,0 ± 0,9 | 4,9 ± 0,4 |
| | FNTSM + obs. | — | 1,8 ± 1,3 | 4,9 ± 0,2 |
| biais_w +0,06 | sans | +0,060 ± 0,005 | 8,2 ± 1,5 | 9,8 ± 1,5 |
| | FNTSM | +0,036 ± 0,001 | 8,1 ± 0,9 | 10,1 ± 0,8 |
| | FNTSM + obs. | +0,001 ± 0,002 | 2,0 ± 0,7 | 4,8 ± 0,6 |
| gain_w ×0,8 | sans | −0,107 ± 0,002 | 29,6 ± 2,2 | 28,8 ± 2,2 |
| | FNTSM | −0,063 ± 0,002 | 14,8 ± 0,9 | 14,5 ± 0,8 |
| | FNTSM + obs. | −0,001 ± 0,002 | 1,9 ± 0,9 | 5,0 ± 0,3 |
| gain_v ×0,8 | sans | −0,029 ± 0,000 | 17,5 ± 0,4 | 13,1 ± 0,2 |
| | FNTSM | −0,020 ± 0,000 | 13,0 ± 0,2 | 9,6 ± 0,4 |
| | FNTSM + obs. | −0,001 ± 0,000 | 2,0 ± 1,1 | 4,9 ± 0,3 |

- **Terme glissant (FNTSM) contre sans** (comparaisons par paires, 5 paires) : la déviation de vitesse baisse de 41 % (gain_w),
  31 % (gain_v) et 40 % (biais_w), IC excluant 0 dans les trois cas. En position, le gain est net en gain_w (29,6 → 14,8 mm)
  et en gain_v (17,5 → 13,0 mm), mais **nul en biais_w** : différence −0,0 ± 2,4 mm loggés (3 paires sur 5), +0,3 ± 2,2 mm
  corrigés. Le terme glissant seul ne rejette pas un biais constant (voir l'étape 8).
- **Observateur contre FNTSM** : la déviation de vitesse tombe de 95 % (biais_w), 98 % (gain_w) et 97 % (gain_v), 5 paires sur 5,
  IC excluant 0. Contre sans boucle interne : 97 à 99 %. En nominal, l'observateur ne change rien à l'erreur (−0,1 ± 1,7 mm :
  il ne dégrade pas le suivi sans perturbation). Les perturbations estimées (`dh_w`, `dh_v`) correspondent aux déviations
  mesurées : −0,110 contre −0,107 rad/s (gain_w), −0,030 contre −0,029 m/s (gain_v), +0,054 ± 0,004 contre +0,060 pour le biais.
- **Agitation** de la commande w (rad/s par pas, moyennes) : sans 0,004 à 0,005 ; FNTSM 0,007 à 0,009 ; FNTSM + observateur
  0,0098 à 0,0105. L'observateur ajoute 0,001 à 0,0035 rad/s par pas au FNTSM selon le cas, avec un écart-type d'essai à essai de
  0,002 à 0,004 : le critère (iii) (même ordre que le FNTSM filtré, 0,006 à 0,008) n'est que **partiellement** atteint.
- **L'erreur de position dépend de l'âge supposé de la pose `/odom`** (non mesuré ; table de sensibilité, 0 / 40 / 80 ms) :
  - robuste : en gain_w (sans 29,0 / FNTSM 15,8 / FNTSM + obs. 9,4 mm à 80 ms) et en biais_w (13,1 / 13,4 / 9,3 mm) ;
  - **non robuste** : en nominal, à 80 ms, les trois configurations se valent (10,2 / 9,5 / 9,4 mm) ; en gain_v, l'avantage de
    FNTSM + observateur sur sans (4,9 contre 13,1 mm à 40 ms) disparaît à 80 ms (9,2 contre 9,1 mm) et FNTSM passe devant (7,6 mm).
    Interprétation (cohérente avec les chiffres, non vérifiée au sol) : avec une pose vieillie, un contrôleur qui annule l'erreur *vue* laisse le robot en avance de `v × âge` (≈ 5 mm à 40 ms,
    10 mm à 80 ms), alors que sans boucle interne le robot est en retard de ≈ 17 mm : l'âge supposé joue en sens inverse.
  - Seule la déviation de vitesse est indépendante de cet âge : **c'est elle qui porte les conclusions**.
- **Fermeture odométrique** (départ → arrêt, 3 tours) : ≈ 25 mm en nominal pour les trois configurations, comme sur la
  validation au sol (22 mm contre 23,9 mm) : c'est le niveau de l'odométrie. Ce n'est pas une mesure de performance : en gain_v elle vaut
  11,7 / 17,1 / 26,6 mm (sans / FNTSM / FNTSM + obs.), probablement parce que le retard de la ligne `sans` se retranche du décalage de l'odométrie (interprétation non vérifiée).
  Seule la mesure au sol (`SOL=1`, phase 3) donne la fermeture réelle.

**Deux essais refaits.** Le 13/11 à 16:20–16:21, deux essais `sans` du bloc 2 étaient aberrants : `gain_v__sans__02`
(66 mm au lieu de ≈ 17,5 ; la vitesse angulaire mesurée passe de +0,445 à −0,661 rad/s en 0,1 s à t = 37,9 s) et
`biais_w__sans__02` (115 mm au lieu de ≈ 8 ; `/odom` figé à partir de t = 19,4 s pendant 28 s, le nœud pilotant à l'aveugle
avec des commandes montant à w ≥ 0,85 rad/s). **Cause déclarée par l'équipe : le robot a été soulevé à la main pour changer sa
position pendant la campagne.** Le lien exact avec le gel de `/odom` n'est pas démontré. Les deux essais ont été
retirés *pour cette cause documentée*, pas à cause de leur résultat, et **refaits le 19/11** ; les logs d'origine sont conservés dans
`campagne/incidents_13_11/`. Sans eux, la ligne `sans` est cohérente avec la simulation (≈ 7,8 et ≈ 17,5 mm) et les 60 essais
retenus ont 5 répétitions par (cas, configuration). Conséquence : ajout du chien de garde sur `/odom` (§ Lecture de l'analyse, étape 9).
Ces deux essais ont été faits un autre jour que les autres du bloc 2 : le bloc 2 couvre donc plusieurs séances.

### Limites de validité des résultats actuels

- **Un essai par cas** (étapes 5 à 7) : pas d'intervalle de confiance. La phase 1 de l'étape 9 y remédie (5 répétitions) ; l'ablation, le choc court et les perturbations physiques restent à faire.
- **Deux essais refaits** (robot soulevé à la main le 13/11, voir ci-dessus) : retirés pour une cause documentée et refaits le 19/11 ; le bloc 2 couvre plusieurs séances.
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

### Conditions expérimentales de l'article et leurs équivalents ici

| Article (Xie et al., 2021, §4) | Ce projet |
|---|---|
| Boucle interne seule, `vd = 0,575 + 0,025 sin(2π·0,2 t)` m/s, `wd = 1,2 + 0,1 sin(2π·0,2 t)` rad/s | non reproduit sur le robot (v max 0,2 m/s) ; boucle interne simulée avec les gains de l'article (`inner_loop_sim.py`) |
| Charge de 3 kg, soit m̂ = 1,67 (+67 % de masse) | `charge` ≈ 0,7 kg : même rapport de masse pour un Burger d'environ 1 kg (étape 10) |
| Choc carré de **0,2 s** sur les roues, comparé au NTSM | choc de 0,6 s (étape 7) ; `choc_w02` : 0,2 s, durée de l'article ; **le NTSM n'est pas implémenté** |
| Droite à 0,5 m/s, cercle R = 0,4 m à 1,2 rad/s, avec choc | cercle R = 0,3 m à 0,12 m/s ; huit |
| Odométrie à partir des encodeurs, période de commande 0,01 s | `/odom` à 20 Hz, retard de la chaîne ≈ 0,15 s |
| Gains externes `κx = 1,7`, `κy = 1,7`, `κφ = 1,5` | `kx = 1,7`, `ky = 30`, `kφ = 6` (retenus pour ce robot) |
| Pas d'observateur (un travail à observateur y est cité comme voisin, réf. [17]) | observateur de perturbation ajouté (extension du projet) |
| Perturbations : charge, choc | ajouts : biais, pertes de gain, tapis, seuil, souffleur Makita ; chocs et rafales **répétés** pendant le parcours |

La comparaison au **NTSM** est le point central de l'article (convergence en temps fini plus rapide) ; elle manque ici.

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
| `mode` | `hybrid` | `hybrid` (approche puis suivi) ou `article` (suivi direct) ; **forcé à `article`** quand un décalage de départ est demandé |
| `start_dx`, `start_dy`, `start_dphi_deg` | 0,0 ; 0,0 ; 0,0 | **départ décalé** (avec `anchor:=robot`) : le début de la trajectoire est décalé de `start_dx` m devant et `start_dy` m à gauche du robot, et de `start_dphi_deg` en cap ; le robot doit la rejoindre. Bornés à ±0,10 m, ±0,10 m, ±30° (au-delà : ramené à la limite, avec un avertissement). Ignorés avec un autre ancrage |
| `kx`, `ky`, `kphi` | 1,7 ; 1,7 ; 1,5 | gains de Kanayama (**utiliser `ky:=30.0 kphi:=6.0`**, gains d'origine ; `ky:=100.0 kphi:=15.0` pour le rattrapage rapide après des chocs répétés, étape 9) |
| `vmax`, `wmax` | 0,22 ; 2,84 | bornes |
| `v_roue_max`, `wheel_sep` | 0,20 ; 0,160 | saturation de roue et empattement |
| `quant_mode` | `none` | `none`, `round` ou `sd` (**utiliser `sd`**) |
| `inner_loop` | `none` | `none`, `ff` (inversion du modèle), `fntsm`, `dob` (inversion + observateur) ou `fntsm_dob` |
| `dob_tau`, `dob_hold` | 0,3 ; 0,5 | observateur : constante du filtre Q (s) ; délai avant application après l'engagement (s) |
| `k1`, `k2` / `k1v`, `k2v` | 5,0 ; 1,0 | gains de la boucle interne, axe angulaire / linéaire |
| `corr_tau`, `dvd_tau` | 0,0 ; 0,15 | filtres de la boucle interne (s) : correction et dérivée de la consigne (**configuration retenue : 0,2 et 0,3**) |
| `pert_t0`, `pert_t1` | 10,0 ; 25,0 | fenêtre de perturbation (s de suivi) |
| `pert_w_bias`, `pert_v_bias` | 0,0 | biais (rad/s, m/s) ; bornés à ±1,0 et ±0,05 (avant le 03/12 : ±0,3) ; une valeur hors limites est ramenée à la limite avec un avertissement |
| `pert_w_gain`, `pert_v_gain` | 1,0 | facteur sur la commande ; borné à 0,5 … 1,5 |
| `pert_period`, `pert_on` | 0,0 ; 0,0 | **rafales** : si `pert_period` > 0 (s), la perturbation n'agit que pendant `pert_on` s à `pert_t0`, `pert_t0 + pert_period`, `pert_t0 + 2 pert_period`, … jusqu'à `pert_t1` ; 0 = fenêtre continue (comportement historique) ; `pert_on` > 0 obligatoire quand `pert_period` > 0 (`pert_on` > `pert_period` est ramené à `pert_period`) |
| `pert_cue` | `false` | `true` : l'horaire (`pert_t0`, `pert_t1`, `pert_period`, `pert_on`) est seulement **signalé** (terminal : `SOUFFLER : rafale k` ; anneau orange et `SOUFFLER_MAINTENANT` dans RViz) ; **rien n'est appliqué** à la commande : pour une perturbation physique faite à la main (souffleur, poussée) |
| `log_extra` | `false` | ajoute les colonnes de vitesse au log |
| `viz` | `false` | `true` : publie la configuration (`/tracking/config`) et l'état (`/tracking/state`) pour `live_view.py` ; sans effet sur la commande ni sur le log |
| `wait_go` | `false` | `true` : le nœud construit la trajectoire, publie sa configuration puis **attend** un message `std_msgs/Empty` sur `/tracking/go` avant de commander (départ à la touche Entrée depuis `rviz_suivi.py --depart`) ; aucun effet si `false` |
| `odom_timeout` | 1,0 | arrêt de sécurité (code de sortie 3) si le contenu de `/odom` ne change plus pendant ce temps en phase TRACK ; 0 = désactivé |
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
l'arrêt), range les essais interrompus par le chien de garde dans `incidents/` ; `ecarts_sol.csv` (`cas,config,rep,ecart_mm`) se remplit à la main.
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
| Le robot **bouge seul** pendant un essai « à blanc » (mode `pert_cue`) | le nœud a été lancé **avec les seules options de la perturbation** : tous les autres paramètres reprennent leur valeur par défaut, donc un cercle de rayon 0,5 m ancré sur l'odométrie, 60 s (`quant_mode` none, sans boucle interne) | **toujours la commande complète** (trajectoire, gains, durée) : seule la partie `pert_*` change d'un essai à l'autre. Le terminal l'indique : `trajectoire circle ancree en (0.30, 0.00, 90 deg)` et `quant_mode none` au lieu de `ancree en (-0.13, …)` et `quant_mode sd` |
| RViz se ferme tout de suite (`rviz2.log` : `Failed to create an OpenGL context. BadValue`, `Unable to create the rendering window after 100 tries`) ; `glxinfo -B` échoue aussi | **le PC n'était pas relié au routeur par le câble** (constat du 05/12 : après rebranchement, RViz s'ouvre ; avant, le serveur X, affichage `:1`, refusait tout contexte GLX, même pour `glxinfo`) | **vérifier d'abord le câble réseau du PC** ; sinon **ne pas insister avec RViz** : `rviz_suivi.py` continue sans lui ; vérifier `echo $DISPLAY $XDG_SESSION_TYPE`, `nvidia-smi` ; fermer puis rouvrir la session graphique (puis redémarrer le PC en dernier recours, après les essais : cela coupe le terminal ssh du robot) ; la mesure du souffleur passe par la vidéo, pas par RViz |
| Un `tracking_node` **oublié** (lancé à 15:02 le 05/12 avec `wait_go:=true`, sans forme ni perturbation) attendait le départ ; `rviz_suivi.py` affichait « Trajectoire reçue : sans boucle interne — sans perturbation » avant tout lancement | les raccourcis `$HUIT2 $AVEC $FORT…` ne sont **pas** dans `env.sh` : collés dans un autre terminal, ils étaient vides, et la touche Entrée du visualiseur aurait fait rouler le robot sur le parcours par défaut | **avant chaque essai** : `ros2 node list \| grep tracking_node` (aucune ligne) et `ros2 topic info /cmd_vel` (`Publisher count: 0`) ; sinon `pkill -INT -f tracking_node.py` (envoie la vitesse nulle) ; **`source raccourcis.sh`** dans chaque terminal (définit les 7 raccourcis et la commande `controle`, qui vérifie domaine 47, raccourcis non vides, aucun `tracking_node`, `/cmd_vel` sans publieur) ; ou passer par `run_campagne.sh`, qui contient ses paramètres |
| Les nouveaux paramètres sont ignorés | anciens fichiers encore utilisés | `grep -c "InnerLoop" tracking_node.py` doit afficher ≥ 3 ; recopier les fichiers |
| Vitesse `/odom` aberrante (pics à 125 rad/s, ±22 %) | bruit de l'odométrie du robot | moyenne glissante sur 3 points et rejet des pics (déjà dans le nœud) ; identifier sur les distances intégrées |
| Erreur loggée ≈ 1 mm avec la boucle interne | la pose vue par le contrôleur est vieillie (≈ 40 ms supposés) | juger sur l'erreur sous perturbation et la colonne `effet` |
| Erreur de suivi réelle ≈ 5 mm même avec la meilleure commande | plancher `v × âge de la pose` (0,12 m/s × 0,04 s) : l'âge de la pose `/odom` est supposé, pas mesuré | conclure sur la déviation de vitesse ; citer le tableau de sensibilité à l'âge ; mesurer l'âge (caméra) si possible |
| L'erreur loggée baisse beaucoup plus que l'erreur réelle avec la boucle interne | la boucle interne réagit à une pose vieillie : elle réduit l'erreur **vue**, pas l'erreur réelle | comparer l'erreur corrigée de l'âge et la déviation de vitesse (`analyse_campagne.py`) |
| Erreur de centaines de mm à partir d'un instant précis, pose et vitesses du log strictement constantes (13/11, `biais_w__sans__02`) | `/odom` n'est plus reçu (ou figé) : le nœud pilotait à l'aveugle | le chien de garde (`odom_timeout`) arrête le robot ; vérifier batterie > 11 V, `ros2 topic hz /odom`, redémarrer le robot si besoin |
| `live_view.py --reel` reste sur « En attente du nœud de suivi » | le nœud n'est pas lancé avec `-p viz:=true`, ou les deux terminaux n'ont pas le même `ROS_DOMAIN_ID` | `source ~/projet_fntsm/env.sh` dans les deux ; `ros2 topic list` doit montrer `/tracking/config` et `/tracking/state` |
| `live_view.py` : pas de fenêtre ou erreur de backend | aucun pilote graphique de Matplotlib (Tk, Qt) trouvé | `python3 -c "import tkinter"` ; sinon utiliser le rejeu en fichier (`--png`, `--gif`), qui n'a pas besoin d'écran |
| `rviz_suivi.py` : « rviz2 introuvable » | RViz2 n'est pas installé (ou pas dans le terminal courant) | `which rviz2` ; `sudo apt install ros-humble-rviz2` (demander à l'encadrant) ; ou ouvrir RViz autrement avec `rviz2 -d suivi.rviz` et lancer le script avec `--sans-rviz` |
| RViz s'ouvre mais la scène est vide (pas de trajectoire bleue) | le nœud n'est pas lancé avec `-p viz:=true`, ou les terminaux n'ont pas le même `ROS_DOMAIN_ID` | le terminal du script doit afficher « Trajectoire recue » ; `ros2 topic list` doit montrer `/tracking/config` et `/suivi/markers` ; dans RViz, Global Options → Fixed Frame = `map` |
| RViz : rien ne s'affiche, ou erreur « Frame [map] does not exist » | la transformation fixe `map → odom` n'est pas arrivée, ou le Fixed Frame n'est pas `map` | `ros2 topic echo /tf_static --once` doit répondre ; Fixed Frame = `map` ; relancer `rviz_suivi.py` |
| « Modele du robot : formes simples (URDF … introuvable) » au lancement, et un robot « lambda » (bloc et deux cylindres) | version 1 du script : message trompeur ; l'URDF existait, mais ses liens s'appellent `${namespace}base_link`… (modèle complété par le bringup) et le script cherchait `base_footprint` : zéro pièce (cause trouvée avec `--diag-modele`, 03/12) | corrigé (substitution de `${namespace}`) ; `python3 rviz_suivi.py --diag-modele` montre ce qui est lu ; en temps réel, RobotModel affiche le vrai TurtleBot |
| RViz : « Global Status: Error » ou RobotModel en rouge avant le lancement du nœud ; robot blanc au centre | le repère `map` n'existait pas tant que le nœud n'avait pas publié sa configuration ; noms de liens `${namespace}…` sans TF correspondante | corrigé : TF identité dès le lancement de `rviz_suivi.py`, noms de liens nettoyés |
| Deux robots superposés (bloc gris + TurtleBot) | l'espace de noms `robot` de « Suivi » (marqueurs) et RobotModel sont tous deux affichés | décocher `robot` dans Displays ▸ Suivi ▸ Namespaces ; en temps réel la version actuelle ne dessine plus de marqueurs de robot |
| Le lidar (tourelle ronde) est visible sur le robot | RobotModel utilise le `/robot_description` du robot, lidar compris ; le réglage `base_scan` du fichier de configuration ne l'a pas masqué | version actuelle : description sans lidar publiée par `rviz_suivi.py` (message « lidar retire » au lancement) ; sinon décocher `base_scan` à la main dans RobotModel ▸ Links |
| Les mots des textes sont séparés de plusieurs lettres (le point médian `·` n'apparaît pas) | RViz2 laisse un trou à la place d'une espace et n'affiche que les caractères ASCII ordinaires de sa police | version 4 : textes en ASCII pur, espaces remplacées par `_`, ponctuation collée (`t=5,7s`) ; si `_` ne convient pas : `--espace .` ou `--espace -` ; `--taille-texte 0.8` pour réduire ; `--texte-accents`, `--espace " "` pour revenir en arrière |
| Les traits sont trop fins ou trop épais dans RViz | épaisseurs par défaut de la version 5 : bande 18 mm, trace 7 mm, arène 8 mm (version 4 : 26, 10 et 12 mm, jugée encore trop épaisse le 03/12) | `--largeur 0.026 --largeur-trace 0.010` (plus épais, comme la version 4) ou `--largeur 0.014 --largeur-trace 0.005` (plus fin) ; trace plus large que la bande = elle la recouvre |
| La trajectoire est là mais le robot n'apparaît pas, ou apparaît sans maillage ; `rviz2.log` : « Could not load resource » ou « package://… » | RViz ne retrouve pas les maillages de `turtlebot3_description` (environnement ROS différent dans le terminal de RViz) | lancer `rviz_suivi.py` depuis un terminal où `ros2 pkg prefix turtlebot3_description` répond ; lire `rviz2.log` (écrit dans le dossier courant) ; envoyer ces lignes |
| Le robot roule mais la trace rouge ne se dessine pas | les états `/tracking/state` n'arrivent pas, ou le robot ne dépasse pas 3 mm entre deux messages | `ros2 topic hz /tracking/state` (≈ 20 Hz) ; la ligne d'état au-dessus de la scène doit changer |
| « DEPART REFUSE : personne n'ecoute /tracking/go » | le nœud n'a pas `wait_go:=true`, ou la découverte DDS n'est pas finie, ou le domaine diffère | vérifier la commande du nœud (`-p viz:=true -p wait_go:=true`) ; attendre quelques secondes et rappuyer sur Entrée |
| « Entree sans effet : le noeud n'attend pas de signal » | `--depart` est donné mais le nœud n'a pas `wait_go:=true` : il est déjà parti | relancer le nœud avec `-p wait_go:=true` |
| Départ décalé demandé (`$LOIN10`…) mais le nœud affiche `mode hybrid`, aucune ligne `DEPART DECALE`, et le robot part de sa position (18:13 le 05/12) | **ROS 2 ignore sans rien dire un `-p nom:=valeur` qu'il ne connaît pas** : ou bien `tracking_node.py` du PC est l'ancienne version, ou bien `$LOIN10` est vide parce que `raccourcis.sh` n'a pas été rechargé dans CE terminal (les variables sont propres à chaque terminal ; ancien `controle` ne testait pas `LOIN10`) | `grep -c start_dx tracking_node.py` (doit donner 4 ou plus), `echo "$LOIN10"` (doit afficher `-p start_dx:=0.10 -p start_dy:=0.10`) ; `source raccourcis.sh` puis `controle` (depuis le 05/12 18:20 il vérifie les deux) ; le log d'un tel essai est un essai normal, à ne pas analyser comme départ décalé |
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
- **Chien de garde** : si `/odom` ne change plus pendant 1 s en phase TRACK (`odom_timeout`), le nœud arrête le robot et sort avec le code 3. Il ne remplace pas la main sur Ctrl+C.
- **RViz** : `rviz_suivi.py` ne commande rien (ni `/cmd_vel`, ni vitesse) : il publie des marqueurs (`/suivi/markers`), la transformation fixe `map → odom` (`/tf_static`) et, seulement avec `--depart`, `/tracking/go`. Il n'y a **aucun robot simulé** dans le domaine 47 : ne pas en ajouter (Gazebo, `turtlebot3_gazebo`…), car il commanderait le vrai robot via `/cmd_vel` ; si on en veut un, prendre un autre domaine (par exemple 48). `live_view.py` et `viz:=true` ne publient aucune commande.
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
| 13/11 | Phase 1 de la campagne : bloc 1 puis début du bloc 2 ; à 16:20–16:21 deux essais `sans` aberrants (`gain_v` : saut de la vitesse angulaire mesurée ; `biais_w` : `/odom` figé 28 s) |
| 17/11 | Phase 1 : blocs 2 (fin), 3 et 4 |
| 19/11 | Phase 1 terminée (bloc 5) : 60 essais, 5 répétitions par (cas, configuration) ; analyse : l'observateur annule la déviation de vitesse (−95 à −98 % contre FNTSM) ; agitation de w : + 0,001 à + 0,0035 rad/s par pas avec l'observateur |
| 19/11 | Cause des deux essais aberrants : robot soulevé à la main (déclaré) ; essais refaits, 60 essais propres ; ajout du **chien de garde sur `/odom`** (`odom_timeout`), `run_campagne.sh` (dossier `incidents/`, arrêt sur incident), `analyse_campagne.py` (médiane, signalement, `--exclure`) |
| 19/11 | **Visualisation et jumeau numérique** (`live_view.py`, `jumeau.py`, paramètre `viz` du nœud) : carte avec trajectoire qui change de couleur, perturbation marquée, robot réel et jumeau au même instant, rejeu, PNG, GIF ; le jumeau reproduit les 12 cases de la phase 1 à 1 mm près ; **non essayé** sur le PC du laboratoire ni sur le robot |
| 19/11 | Demande : affichage **dans Gazebo** plutôt que dans une fenêtre. Gazebo 11 présent sur CO-ROBOT09 (`gzserver 11.10.2`, `gazebo_ros`, `gazebo_msgs`), `turtlebot3_gazebo` absent. `gazebo_viz.py` et `lancer_gazebo.sh` : scène d'affichage (aucun robot piloté), testés hors Gazebo ; **abandonnés le 27/11** (voir plus bas) |
| 19/11 | Précision de la demande : le **TurtleBot doit se déplacer dans Gazebo en même temps que le robot réel**, sur un parcours défini au départ et coloré **seulement** au passage du robot, en temps réel. `gazebo_viz.py` refait : TurtleBot3 simulé par la physique de Gazebo (plugin `diff_drive`, espace de noms `/sim`), piloté par le même `tracking_node.py` (sous-processus, topics remappés), robot réel recopié en direct, parcours à deux voies, départ commun à la touche Entrée (`wait_go:=true` + `/tracking/go`), vérification de sécurité avant le départ ; testé hors Gazebo (4 scénarios) ; **abandonné le 27/11** (voir plus bas) |
| 27/11 | **Changement de demande** : pas de robot simulé ni de Gazebo ; il faut **RViz**, avec le **TurtleBot3 Burger réel** (sans lidar), la **trajectoire en bleu** définie au lancement du nœud réel, et une **trace rouge** dessinée derrière le robot pendant qu'il roule. `gazebo_viz.py`, `lancer_gazebo.sh` et leurs SDF sont **abandonnés** (jamais vus à l'écran) ; **`rviz_suivi.py`** les remplace (testé hors RViz : faux ROS + messages réels du nœud ; **à essayer sur le PC** : rendu RViz2, maillages) |
| 03/12 | **Premier essai de `rviz_suivi.py` sur le PC** : RViz, arène, cercle bleu, TurtleBot réel (RobotModel) au bon endroit ; `/tracking/go` reçu par le nœud réel. Défauts vus : lidar visible, robot « lambda » (URDF non lu), textes à espaces démesurées. Cause du robot « lambda » trouvée avec `--diag-modele` : noms de liens `${namespace}…`. Corrigés (RobotModel sans lidar en temps réel, lecture d'URDF, `--diag-modele`, textes), puis rendu retravaillé (bande bleue à halo et pointillés, trace rouge à liseré et dégradé, damier départ/arrivée, flèches de sens, sol clair, compteur de tours, fin d'essai `TERMINE`) ; testés hors RViz ; **à reconfirmer sur le PC** |
| 03/12 | **Essais d'un tour sur le robot (version 3)** : lidar absent, trace rouge derrière le robot, perturbation affichée, `TERMINE` à la fin du tour, robot arrêté sur le damier. Demande : traits plus fins, rendu plus net. **Version 4** : bande bleue 26 mm, trace rouge 10 mm dessinée dans la bande, arène 12 mm, chevrons fins, damier réduit, étiquette sur un mât, anneau orange, textes en ASCII sans espace (`_`) sur le sol de l'arène ; testés hors RViz ; **à confirmer dans RViz** |
| 03/12 | **Version 4 vue sur le PC** : textes en `_` lisibles, bande bleue + trace rouge nets, robot arrêté sur le damier ; traits à affiner encore. **Nouvelles consignes** : (1) traits encore plus fins (**version 5** : bande 18 mm, trace 7 mm, arène 8 mm) ; (2) perturbation physique = **souffleur Makita 18 V 5,0 Ah** tenu à la main ; (3) l'encadrant : les perturbations doivent être appliquées **plusieurs fois au cours d'un parcours**, pas une seule. Ajouts : **rafales** (`pert_period`, `pert_on` : `tracking_core.py`, `tracking_node.py`), **mode repère** `pert_cue` (horaire signalé, rien d'appliqué : pour le souffleur), cas `chocs_w`, `rafales_w`, `souffle_rafales` (`run_campagne.sh`, `jumeau.py`, `analyse_campagne.py`, `inner_loop_robot_sim.py`), affichage des rafales (`live_view.py`, `rviz_suivi.py`) ; valeurs par défaut inchangées (logs identiques) ; **testé hors robot seulement** |
| 03/12 | **Nouvelle demande : tester aussi le huit**, pas seulement le cercle, pour les rafales et le souffleur. Ajouts : `FORME=huit` dans `run_campagne.sh` (2 huits de 62,8 s, `forme.txt` par dossier, refus de mélanger les formes), forme `cas:config:huit` dans `jumeau.py`, `rviz_suivi.py`, `live_view.py`, compteur `huit 1/2` dans RViz, analyse inchangée (affiche la forme) ; le nœud n'a pas changé. Testé hors robot : 36 essais du jumeau sur le huit, RViz en prévisualisation (15 pions, trace à moins de 7 mm de la trajectoire) |
| 03/12 | **Premiers essais réels des rafales** (cercle et huit, FNTSM + observateur, RViz v5) : le rendu est bon (traits fins, 11 puis 15 pions, compteur `huit_2/2`, robot et trace synchrones), les nœuds se terminent normalement ; erreur moyenne 3,8 mm (cercle) et 2,5 mm (huit), pic 23,6 et 22,2 mm. **Constat : la perturbation (+0,3 rad/s, 0,4 s) est trop légère, on ne la voit pas** ; limite du nœud portée à ±1,0 rad/s (avertissement si dépassée), cas `chocs_moy` (+0,6) et `chocs_fort` (+1,0 rad/s pendant 1 s) ; piège noté : un essai « à blanc » lancé sans les paramètres de base fait rouler le robot sur le parcours par défaut |
| 03/12 | **Essais réels des chocs forts** (cercle et huit, RViz) : la perturbation est maintenant bien visible (moyenne 44 mm sans boucle, 21 mm avec FNTSM + observateur, cercle ; 76 et 37 mm, huit), le jumeau prévoit les moyennes à 6 à 20 % près. **Remarque de l'encadrant : le robot ne retrouve pas sa trajectoire entre deux chocs**, même avec FNTSM. Cause : la boucle externe (`ky` = 30, `kφ` = 6) a une constante de temps de 2,8 s à 0,12 m/s. Remède étudié sur le jumeau : `ky` = 100, `kφ` = 15 (retour < 10 mm en 1,1 s, écart 0,5 s avant le choc suivant 1,3 mm avec FNTSM + observateur) ; `KY` / `KPHI` dans `run_campagne.sh` (`gains.txt`), **à essayer sur le robot** ; un 6ᵉ essai (mode repère, souffleur à blanc) arrêté à 12 s par l'arrêt de sécurité (`/odom` figé) |
| 03/12 | **Essais réels à `ky` = 100, `kφ` = 15** (cercle sans boucle et avec FNTSM + observateur, huit avec FNTSM + observateur, `chocs_fort`) : erreur moyenne 17,7 / 8,2 / 11,2 mm contre 44,4 / 21,0 / 37,1 mm à 30 / 6, soit 2,5 à 3,3 fois moins ; la trace reste bien plus près de la ligne dans RViz ; **le jumeau avait prévu les valeurs** (8,2 / 23,1 ; 19,2 / 45,7 ; 11,0 / 25,2). Ajout de `analyse_retour.py` (pic, écart avant le choc suivant, temps de retour sous 10 mm, figure) |
| 03/12 | **`analyse_retour.py` sur les logs réels** (`chocs_fort`) : 0,5 s avant le choc suivant, la trace est à 14 mm (cercle) et 34 mm (huit) de la ligne avec FNTSM + observateur à 30 / 6, et à 39 et 74 mm sans boucle interne ; **à 100 / 15 : 0,4 mm (cercle, FNTSM + observateur), 2,7 mm (cercle, sans boucle), 5,7 mm (huit, FNTSM + observateur), mais 14,9 mm (huit, sans boucle interne)**. Le jumeau l'avait prévu (1,1 ; 2,2 ; 4,6 ; 15,2 mm). La boucle interne divise le pic par 2, les gains externes décident du retour ; **sur le huit les gains externes seuls ne suffisent pas** |
| 03/12 | **Huit sans boucle interne à 100 / 15** (réel) : 24,7 / 51,9 mm contre 76,1 / 136,4 mm à 30 / 6 (÷ 3,1), jumeau 24,9 / 52,8 mm (même base). **Essai à blanc du souffleur (`pert_cue`) réussi** : 11 rafales signalées, rien appliqué, pas de gel de `/odom`, erreur moyenne 1,0 mm (max 19,3 mm au démarrage, jumeau 23 à 26 mm) |
| 03/12 | **Défaut corrigé dans `analyse_retour.py`** : la première version comptait comme « retour » le premier passage sous 10 mm, donc une trace qui **traverse** la ligne en s'en éloignant (huit, 30 / 6 : retour « en 1,4 à 1,9 s » alors que l'écart restait de 80 mm). Un retour est maintenant : l'écart repasse sous le seuil **et y reste** jusqu'au choc suivant. Effet sur le jumeau : cercle avec FNTSM + observateur à 30 / 6, 3 à 6 chocs revenus sur 10 (au lieu de 6) ; huit à 30 / 6, 0 sur 14 (au lieu de 3) ; cas à 100 / 15 inchangés (cercle 10 sur 10, huit avec FNTSM + observateur 14 sur 14, huit sans boucle 3 sur 14). **Relancé sur les logs réels** : cercle FNTSM + observateur 3 sur 10 à 30 / 6 et 10 sur 10 à 100 / 15 (1,1 s) ; cercle sans boucle 0 sur 10 puis 10 sur 10 (1,9 s) ; huit FNTSM + observateur 0 sur 14 puis **14 sur 14** (2,0 s) ; huit sans boucle 0 sur 14 puis 4 sur 14 (2,4 s). Le jumeau donne les mêmes décomptes sauf un (3 sur 14) |
| 03/12 | **Campagne `campagne_g100` (cercle, `ky` = 100, `kφ` = 15, 24 essais)** : erreur loggée à `chocs_fort` 19,4 / 14,2 / 12,2 / **9,3 mm** (sans / FNTSM / observateur seul / FNTSM + observateur), jumeau 19,2 / 14,0 / 11,5 / 8,2 ; à `chocs_moy` 11,8 / 9,8 / 7,0 / **4,2 mm** ; ordre confirmé et indépendant de l'âge supposé de la pose ; chocs forts : toutes les différences significatives, FNTSM + observateur −52 % contre sans ; un essai `chocs_moy`/FNTSM seul à 13,4 mm (à examiner) ; agitation +33 % par rapport au jumeau |
| 03/12 | **Campagne `campagne_g100_huit` (huit, `ky` = 100, `kφ` = 15, 24 essais)** : erreur loggée à `chocs_fort` 26,7 / 20,4 / 17,6 / **12,5 mm** (sans / FNTSM / observateur seul / FNTSM + observateur), jumeau 26,6 / 19,7 / 15,2 / 11,0 ; à `chocs_moy` 16,9 / 11,1 / 8,4 / **5,0 mm** ; ordre confirmé et indépendant de l'âge supposé ; FNTSM + observateur −71 % et −53 % contre sans. Incidents : robot bloqué contre une chaise (essai non identifié), 3 coupures de `/odom` de 0,45 à 0,85 s ; analyse de sensibilité sans les 4 essais suspects : moyennes déplacées de 1,1 mm au plus, ordre inchangé |
| 04/12 | **Essai réel à 150 / 20 (huit et cercle, FNTSM + observateur, `chocs_fort`, un essai chacun)** : écart moyen 8,1 mm (huit, contre 11,7 à 100 / 15 en campagne : −31 %) et 5,6 mm (cercle, contre 8,5 : −34 %), retour sous 10 mm en 1,3 s et 0,7 s (2,1 s et 1,2 s), tous les chocs revenus, agitation de w +2 % et +8 %, pas d'oscillation visible ; conforme au jumeau (8 et 6 à 7 mm). Retenu comme résultat complémentaire ; le souffleur reste à 100 / 15. |
| 04/12 | **Essai à blanc réel du huit, un seul passage (31,4 s, FNTSM + observateur, `pert_cue`, personne ne souffle)** : les 7 rafales sont signalées à 5,1 / 9,0 / 13,0 / 17,0 / 21,0 / 25,0 / 29,0 s de suivi, chacune de 1,0 s (« fin de la rafale »), rien n'est appliqué à la commande ; erreur loggée moyenne 1,4 mm, maximum 22,6 mm (démarrage, comme au cercle) ; robot arrêté à la durée, vitesse nulle envoyée. |
| 04/12 | **Premier pilote avec le souffleur : arrêt de sécurité à t = 1,1 s (`/odom` figé 1,0 s), avant toute rafale.** Cause : robot éloigné du PC (bruit du souffleur) → `/odom` à 9,5–14,9 Hz, trous de 0,9 à 1,4 s (batterie 11,63 V, hors de cause). Ajout de `verif_lien.py` (feu vert ≥ 18 Hz et trou ≤ 0,15 s) et du contrôle automatique avant chaque essai dans `run_campagne.sh` (`LIEN=0` pour le désactiver). Les trois coupures de `/odom` de la campagne du huit restent inexpliquées (une cause de liaison n'est pas exclue : hypothèse non vérifiée). |
| 04/12 | **Consigne : un seul tour par essai.** `run_campagne.sh` : option `TOURS=1` (cercle 15,7 s, huit 31,4 s ; seuil de lignes de log proportionnel à la durée ; un dossier = un nombre de tours). Souffleur : 3 rafales au cercle, 7 au huit, 5 blocs. |
| 04/12 | **Préparation du souffleur Makita** : (1) `run_campagne.sh` corrigé : le signal « SOUFFLER : rafale k » n'apparaissait pas à l'écran pendant une campagne (sortie du nœud redirigée vers un fichier) ; il est maintenant recopié dans le terminal avec un bip pour `souffle_rafales`, et l'option `VIZ=1` publie pour RViz (testé avec un nœud factice, y compris l'arrêt par Ctrl+C) ; (2) `analyse_retour.py` : colonne « agit. w » (même définition que `rug_w`) ; (3) raccourcis `$AVEC $FORT $BLANC $VIZ…` écrits en toutes lettres (ils n'étaient que cités) ; (4) « Séquence Makita pas à pas » (étape 10) : repères, force au pendule à 3 / 2,5 / 2 m, test de glissement à l'arrêt, essai pilote, campagne `campagne_souffle` (9 essais, `SOL=1`), analyse, feuille de notes, sécurité ; (5) correction du protocole : gâchette **à fond** pendant chaque rafale (le verrou ne sert qu'à mesurer la force) et souffleur **pivoté vers le robot** sur son support (un souffleur fixe visé sur le centre du cercle donnerait une force très inégale d'une rafale à l'autre) ; essai à 150 / 20 laissé facultatif avec critères de décision. |
| 05/12 | **Pilote du souffleur à 3 m, près du PC (huit, un passage, FNTSM + observateur)** : liaison propre (20,0 Hz, trou de 0,06 s sur 60 s, deux fois ; `power_save` du Pi coupé jusqu'au prochain redémarrage), 7 rafales signalées, pics d'écart 0,9 à 2,5 mm, moyenne 0,7 mm, agitation de `w` 0,014 ; **aucun effet attendu à 3 m** (force ≈ 1,6 N, seuil de glissement 4,9 à 8,8 N). Remarque de l'encadrant relayée : la commande ne doit pas prédire les perturbations (aléatoires, indépendantes, en continu ou par rafales) : le nœud ne connaît pas l'horaire ; horaire aléatoire et cas continu pas encore écrits. Constat : RViz et le log montrent `/odom`, donc pas la position réelle. |
| 05/12 | **Mesure directe par smartphone** : `analyse_video.py` (suivi de 2 pastilles de couleur, homographie des 4 repères, calage sur le log, tableau par rafale, figure), mode d'emploi du montage ; testé sur vidéos synthétiques seulement. Un essai de `rviz_suivi.py --depart` : RViz a planté (rapport de plantage d'Ubuntu) et le visualiseur affichait « Trajectoire reçue : sans boucle interne — sans perturbation » alors qu'aucun nœud n'avait été lancé dans la séance : **vérification faite : un `tracking_node` oublié (15:02, `wait_go:=true`, raccourcis vides) attendait le départ** (arrêté par `pkill -INT`, piège ajouté au §11) ; **le même oubli s'est reproduit 17 minutes plus tard** (raccourcis vides dans le terminal : cercle par défaut, sans boucle interne, nœud arrêté par Ctrl+C avant tout départ) → ajout de `raccourcis.sh` (variables + commande `controle`, testé avec un faux `ros2`) ; **RViz ne démarre plus sur le PC** (`rviz2.log` : « Unable to create a suitable GLXContext », 100 essais puis `Aborted`) ; **même `glxinfo -B` échoue** (`X_GLXCreateNewContext`, `BadValue`, affichage `:1`) : c'est le serveur graphique qui refuse les contextes GLX, pas le code du projet ; **résolu : RViz s'est de nouveau ouvert à 15:41 le 05/12 ; cause indiquée par l'équipe : la connexion au routeur (le PC n'était pas relié par le câble)** ; le mécanisme n'a pas été vérifié ; **hypothèse à tester** : la liaison du PC au routeur a pu jouer aussi dans les trous de `/odom` du 04/12 (essai « éloigné ») et de la campagne du huit, à revérifier avec `verif_lien.py --duree 60` à l'endroit éloigné, PC câblé ; RViz n'est pas nécessaire pour le pilote ni la campagne (la mesure retenue est la vidéo). |
| 05/12 | **RViz version 6 : tous les traits à la moitié** (demande : « bien bien fins ») : option `--fin` de `rviz_suivi.py` (défaut 0,5 ; 1 = version 5 ; 0,35 = encore plus fin) qui multiplie **toutes** les largeurs de traits : bande bleue 18 → 9 mm (halo 36 → 18), trace rouge 7 → 3,5 mm (liseré 10 → 5), arène 8 → 4, chevrons 3 → 1,5, bande de rafale 30 → 15, anneau 6 → 3 ; vérifié hors RViz sur les 25 traits d'un huit (rapport 0,5 exactement) ; **rendu dans RViz à confirmer sur le PC** ; la mesure n'en dépend pas. |
| 05/12 | **Trois pilotes réels du souffleur (huit, un passage, FNTSM + observateur, `pert_cue`, RViz) : distance annoncée 2,5 m, EN RÉALITÉ BUSE À 5 CM DU ROBOT OU MOINS, à hauteur des roues** (constat de l'équipe à 16:39 : la distance n'a pas été mesurée ; les noms `…_2m5…` des logs sont trompeurs ; **hors du protocole : jamais à moins de 1,5 m**) : 7 rafales signalées à 5,0 / 9,0 / 13,0 / 17,0 / 21,0 / 25,0 / 29,0 s de suivi (essai 2 : 5,0 / 9,1 / 13,0 / 17,1…), nœud arrêté normalement, vitesse nulle envoyée ; RViz : « TERMINE erreur moyenne 4,2 mm, max 35,6 mm » (essai 1) et « 2,5 mm, max 19,4 mm » (essai 2). **Le second essai a écrasé le log du premier (même `log_path`)** : un nom par essai. Ces valeurs viennent de l'odométrie ; la force réelle appliquée par le souffleur et le glissement ne sont pas mesurés. **RViz version 7 : plus aucune perturbation dessinée d'avance** (demande : une perturbation réelle est aléatoire et inconnue de la commande, la montrer à l'avance est « pas naturel ») : suppression des boules, bandes et poteaux orange du décor fixe (rafales, chocs, perturbation continue) ; l'anneau orange autour du robot reste pendant la perturbation, et **une pastille orange est posée à l'endroit où le robot se trouvait quand elle a commencé** (60 au plus, effacées au début d'un nouvel essai) ; testé hors RViz (aucun marqueur `pert_*` dans le décor ; 7 fronts montants détectés pour 7 rafales, à 5 / 9 / … / 29 s) ; **rendu à confirmer sur le PC**. |
| 05/12 | **RViz version 8 : seule une perturbation RESSENTIE est marquée** (remarque : « ça doit être aléatoire, on ne peut pas prédire où il y aura perturbation ; ne marquer en orange que s'il ressent une perturbation ») : la version 7 posait une pastille à chaque début de rafale de l'**horaire**, donc à des endroits et des instants déterminés. Maintenant : `tracking_node.py` publie dans son état (viz seulement) l'estimation de l'observateur `dh = [v, w]` ; `rviz_suivi.py` marque (anneau, ligne `PERTURBATION_RESSENTIE`, pastille à la position du robot) quand `|dh_w| > 0,15 rad/s` ou `|dh_v| > 0,03 m/s` pendant 2 pas, jusqu'à 3 pas sous la moitié du seuil ; le seuil est relevé automatiquement si le bruit de l'estimation (1 à 4 s de suivi, médiane + 6 écarts MAD, plafonné à 0,5 rad/s et 0,08 m/s) est plus fort ; options `--seuil-w`, `--seuil-v`, `--signal-souffleur` (affiche l'horaire, aide pour la personne qui souffle) ; l'horaire n'est plus dans le titre en mode repère. **Sans observateur** (`sans`, `fntsm`) ou avec l'ancien nœud, rien n'est marqué (message dans le terminal). Testé hors ROS sur des signaux simulés (choc de 1,0 rad/s : 7 pastilles sur 7 ; effet de 0,3 rad/s : 7 sur 7 ; aucun effet : 0 ; bruit fort : 0 sans choc, 7 avec ; trois chocs aléatoires : 3) ; **non testé sur le robot : les seuils n'ont pas été calibrés sur du vrai bruit d'observateur** ; l'estimation retarde d'environ 0,3 s (`dob_tau`). **Limite** : à 2,5–3 m, si les roues retiennent la force, l'observateur ne ressent rien et rien n'est marqué, ce qui est la mesure, pas une panne ; le glissement se mesure à la vidéo. |
| 05/12 | **3ᵉ pilote (`souffle_pilote_2m5_c.csv`, buse à ≤ 5 cm)** : pics d'écart de la trace 2,1 / 14,6 / 50,2 / 41,8 / 16,5 / 2,4 / 4,2 mm, moyen 9,8 mm, max 50,2 mm, 3 rafales sur 6 « revenues », agit. w 0,024 ; **estimation de l'observateur** (`dh_w`) : bruit 1 à 4 s : médiane 0,048, max 0,089 rad/s ; par rafale 0,07 / 0,04 / **0,30 / 0,30 / 0,30** / 0,03 / **0,29** : quatre rafales ressenties (3, 4, 5 et 7), les quatre pastilles vues dans RViz ; les valeurs 0,30 reviennent : **plafond de l'estimation à 0,3 rad/s, confirmé le 08/12 dans `inner_loop.py` du PC** (`InnerLoop` : `dmax_v=0.06` m/s et `dmax_w=0.30` rad/s, passés à `AxisDOB` ; `d_hat` est borné à ±`d_max` ; cohérent avec 0,19 / 0,20 pour des chocs logiciels de +0,6 / +1,0 rad/s le 03/12) ; les seuils par défaut de l'affichage (0,15 rad/s) tombent bien entre le bruit et les événements. Le robot **a glissé visiblement** (non mesuré) : l'odométrie sous-estime ; la rafale 2 (pic 14,6 mm, estimation au niveau du bruit) et la rafale 7 (estimation 0,29, pic 4,2 mm) montrent que l'estimation et l'écart ne coïncident pas toujours. **Ces essais ne se rattachent à aucune distance** : à ≤ 5 cm la force du jet plafonne à la poussée de la buse (de l'ordre de 10 à 15 N, estimation à ± 50 %), au-dessus du seuil de renversement (≈ 7,8 N) ; ne pas recommencer : essai à 1,5 m minimum, buse sur un repère au sol. |
| 05/12 | **`analyse_retour.py --ressenti`** : les instants du souffleur tenu à la main ne suivent pas le signal (pilote `_c` : perturbation ressentie de 11,7 à 18,2 s, de 18,9 à 19,7 s, de 20,1 à 21,6 s et de 29,4 à 30,6 s ; rien aux signaux 1, 2 et 6 ; le « pic de la rafale 3 » de 50 mm correspondait à 6,5 s de souffle continu). Le mode `--ressenti` calcule, pour chaque perturbation ressentie par l'observateur (`dh_v`, `dh_w` du log, mêmes seuils et même détecteur que `rviz_suivi.py`, fusion des évènements séparés de moins de 0,5 s) : début, fin, durée, pic de l'écart jusqu'à l'évènement suivant, écart 0,5 s avant le suivant, temps de retour ; figure avec bandes sur les instants ressentis ; options `--fusion`, `--seuil-w`, `--seuil-v` ; refus explicite sans colonnes `dh_*` (`sans`, `fntsm`). L'ancien mode (horaire) est inchangé. Testé sur des logs de synthèse (3 évènements retrouvés, fusion, refus sans observateur, non-régression du mode horaire), **puis sur le log réel `_c` (17:00)** : seuils |dh_w| > 0,17 rad/s (relevé automatiquement : bruit médian 0,048) et |dh_v| > 0,03 m/s ; **3 perturbations ressenties, comme prévu** : 11,7 → 18,1 s (6,5 s, pic 50,2 mm, écart 0,5 s avant la suivante 10,0 mm, retour sous 10 mm en 0,5 s), 18,9 → 21,6 s (2,7 s, pic 16,5 mm, 2,8 mm avant la suivante, retour en 1,0 s), 29,5 → 30,6 s (1,1 s, pic 4,2 mm, non comptée : moins de 2 s de recul) ; résumé : écart moyen 9,8 mm, max 50,2 mm, pic moyen 33,4 mm, 2 revenus sur 2, retour moyen 0,8 s. **Le « retour » du premier événement est limite** (10,0 mm avant le suivant, pour un seuil de 10 mm). Un essai, deux événements comptés, buse à ≤ 5 cm : un pilote, pas un résultat. Pour `sans` et `fntsm`, il faudra dater le souffle autrement (bande son de la vidéo : pas encore écrit). |
| 05/12 | **Départ éloigné, hors de la surface de la trajectoire** (remarque de 18:01 : « un peu plus loin, hors de la surface de sa trajectoire »). **Erreur de la 1ʳᵉ version, corrigée** : 5 cm à gauche au huit laissent le robot SUR l'autre branche de la trajectoire (distance à la trajectoire 0,0 cm, la règle pair-impair le classe « hors » parce que le point est sur la frontière : seule la distance de 0,0 cm est parlante) : le décalage n'éloignait pas le robot. Limites relevées (±0,40 m, ±45°), position du robot DANS / HORS de la surface et distance à la trajectoire affichées au lancement du nœud, raccourcis `LOIN10`, `LOIN18`, `LOIN25` (robot derrière à droite du croisement du huit, hors de la surface, à ≈ 10 / 18 / 26 cm), jumeau reconstruit (boucle externe seule) : convergence en 2,5 / 4,2 / 5,2 s, pas de marche arrière, |w| ≤ 1,27 rad/s, emprise ≈ 75 cm sur 75 cm (+ marge). **Non essayé sur le robot ; la distance de départ à retenir (10, 18 ou 25 cm) est le choix de l'équipe.** |
| 05/12 | **Départ décalé** (demande de 17:29 : le robot ne démarre pas sur sa trajectoire mais à quelques centimètres, essaie de la rejoindre, avec des perturbations physiques possibles ; but : pousser le sujet vers d'autres situations, les autres cas étant « plus que bons »). **Constat dans le code** : en mode `hybrid`, la phase d'approche ramène le robot sur le point de départ (à 3 cm près) AVANT le suivi : un décalage de départ était donc effacé. Ajout de `start_dx`, `start_dy`, `start_dphi_deg` (`tracking_node.py`, détail à « Étape 10 bis »), de `analyse_depart.py`, des raccourcis `DEC3 DEC5 DEC5CAP FNTSM`, de l'option `--base T0 T1` de `analyse_retour.py --ressenti` et de `rviz_suivi.py` (fenêtre de bruit de fond de l'observateur, à prendre après la convergence). Testé sur un jumeau reconstruit ici, boucle externe seule, `sans` : 5 cm → passage sous 10 mm en ≈ 2 s ; rien n'est simulé pour `fntsm` / `fntsm_dob` (l'`inner_loop.py` de l'espace de travail est l'ancienne version). **Critère de convergence** : la distance au point de référence, pas à la trace (au huit, le robot décalé est déjà sur l'autre branche de la trajectoire : distance à la trace ≈ 0 au 1er pas, trompeur). Trouvé en passant : `jumeau.simulate` ne tient pas compte des paramètres à partir du 2ᵉ appel dans un même processus (la classe factice du nœud est recréée alors que le module est déjà importé) : un essai par processus, ce que fait `jumeau.py` en ligne de commande. **Non essayé sur le robot.** |
| 08/12 | **Départ à 10 cm, essais réels** (détail et tableaux à « Étape 10 bis, Résultats réels »). Essais sans poussée : passage sous 10 mm en 2,5 / 3,1 / 3,2 s pour `sans` / `fntsm` / `fntsm_dob`, rattrapage presque identique. **Essai `fntsm_dob` de samedi 18:45 perdu** : `loin10_fntsm_dob_a.csv` a été réécrit samedi à 18:51 (même nom de log, 3ᵉ fois que cela arrive) ; l'essai sans poussée a été refait sous `loin10_fntsm_dob_np.csv`. Mon premier diagnostic (« le fichier date d'aujourd'hui ? ») était faux : la date de modification ne distinguait pas samedi 18:45 de samedi 18:51. Essais avec poussées au pied : écart ensuite 9,2 / 5,1 / 2,0 mm (moyen) pour `sans` / `fntsm` / `fntsm_dob`, aperçu non contrôlé. **Fausse alerte de l'observateur au rattrapage** constatée deux fois : au pic, `|w|` envoyé 1,36 rad/s contre 0,74 demandé par la boucle externe (0,76 et 0,78 pour `sans` et `fntsm` : l'excès vient de l'observateur), à 3,8 s, l'instant où `dh_w` atteint son plafond (0,30 rad/s) ; `inner_loop.py` : `d_raw = (y − ym_f) / K` (vitesse mesurée moins réponse du modèle, moyennée sur 3 pas), filtré par `dob_tau`, borné à ±`d_max` (0,30 rad/s en `w`, 0,06 m/s en `v`) : un défaut du modèle (gain, retard) pendant une variation rapide de la commande ressemble à une perturbation. `analyse_depart.py` : colonnes d'effort `|w| ext.` / `|w| env.` sur les 10 premières secondes avec l'instant du pic (l'ancien `|w| max` s'arrêtait à la convergence et ratait le pic de 3,8 s). Choix de la suite (poussées répétées avec détection sur le log, ou perturbation logicielle après le décalage) : **à décider**. |
| 08/12 | **Résultats réels de la série `loin10` / `loin10_pousse`** (30 essais, 12:28 ; relu à 12:40 avec les colonnes « fenêtre » et « par poussée ») : détail à « Étape 10 bis, Résultats réels de la série ». Sans poussée : ordre net (3,2 / 0,9 / 0,8 mm), `fntsm` et `fntsm_dob` indiscernables. Avec poussées, en valeur absolue : `fntsm_dob` < `fntsm` < `sans` (écart moyen de la fenêtre 1,7 / 2,7 / 4,0 mm ; pic par poussée 4,4 / 6,1 / 12,8 mm ; revenues sous 10 mm 28/28, 26/27, 11/15) ; le **surcoût** de la poussée ne départage pas (+1,1 / +2,0 / +1,2 mm). **Ma première lecture (+0,9 mm au maximum pour `fntsm_dob`) était un artefact du plancher de 9 mm** de l'écart « ensuite » : corrigée. À dose égale, seul l'écart `fntsm_dob` / `fntsm` n'est pas expliqué par l'écart de base. Départs perturbés : **10 essais sur 30**, exactement ceux dont la convergence est lente (perturbation ressentie dès 0,5 s ; 8 sur 15 avec poussées, 2 sur 15 sans, p ≈ 0,05) ; cause non établie (contact de l'opérateur ou accrochage au démarrage) ; les 10 essais sont à refaire ; `run_campagne.sh` demande maintenant de rester à plus de 50 cm du robot avant le signal, `analyse_depart.py --dossier` liste les perturbations avant 6 s. |
| 08/12 | **Reprises des départs perturbés et état final de la série** (13:12) : 10 essais refaits, puis 2 : il reste **1 essai perturbé sur 30** (`loin10_pousse__sans__01`, trois fois de suite, 4,2 / 4,3 / 4,2 s, début à 0,6 s ; cause non établie). Résultats finaux : sans poussée 3,2 / 0,9 / 0,8 mm ; avec poussées, écart moyen de la fenêtre 4,3 / 2,6 / 1,8 mm, pic par poussée 9,7 / 5,7 / 4,2 mm, revenues sous 10 mm 20/23, 23/23, 28/28 ; le surcoût ne départage pas (+1,4 / +1,8 / +1,3 mm). **Établi** : `fntsm_dob` meilleur que `sans` (4 blocs sur 5, malgré la plus forte dose). **Non établi** : `fntsm_dob` meilleur que `fntsm` (3 blocs sur 5 ; ≈ 1 mm au-delà de l'écart de base, indice faible). L'avantage de `fntsm` sur `sans` est du même ordre que l'écart de base. Poussées modérées ; piste non vérifiée : plafond `d_max` de l'observateur (0,30 rad/s). `sans` : 8,0 poussées comptées pour 4,6 détectées par essai : non expliqué. Essai non réalisé en aveugle. |
| 08/12 | **Série départ décalé + perturbation physique** (« fais le meilleur choix » ; puis 11:23 : « n'oublie pas le souffleur Makita »). Choix : **poussées au pied répétées**, détection sur le log, et souffleur en second cas. Ajouts : `obs_hl.py` (estimateur hors ligne ; jumeau : 5 rafales retrouvées, pas de fausse alerte ; **à valider sur vos logs réels** avec `--valider`), `--hors-ligne` (`analyse_retour.py --ressenti`, `analyse_depart.py`), `analyse_depart.py --dossier` (série complète, dose, surcoût), cas `loin10` / `loin10_pousse` / `loin10_souffle` dans `run_campagne.sh` (huit seulement, replacement du robot avant chaque essai, `DIST` obligatoire au souffleur, `poussees.csv`) et dans la table de `analyse_campagne.py`. **Validé sur vos logs réels (11:44) : corrélation 1,000 avec `dh_w` embarqué** (`obs_hl.py --valider`). `jumeau.py` ne gère pas le départ décalé : cas non ajoutés. Testé hors robot seulement (faux nœud, logs du jumeau). (`np.trapz` n'existe plus en numpy 2 : la dose est une somme de trapèzes, valable avec les deux versions.) |
| 08/12 | **Présentation : fiche de commandes et figures bilingues** (demande de 13:19). `DEMO_COMMANDES.md` : RViz, démonstration enchaînée par forme (`ORDRE_FIXE=1 ENTREE=1 VIZ=1 run_campagne.sh`), protocole des poussées, mise au point du souffleur (distance **non choisie**), captures, vidéos, figures. `figures_presentation.py` : une figure par cas et par langue (`_fr.png` / `_en.png`, couleurs fixes bleu/orange/vert), synthèse, départ décalé, observateur, série de 30 essais, CSV des chiffres ; testé sur les logs du **jumeau numérique** (pas encore sur les logs réels : à vérifier sur le PC). Limites écrites dans la fiche : un essai par configuration = illustration, écart = odométrie, force non mesurée, estimation plafonnée à ±0,30 rad/s. |
| 08/12 | **Souffleur à des instants libres** (demande de 13:46 : « aléatoire … plus naturel, comme dans la nature »). Le souffleur à horaire fixe (une rafale toutes les 4 s, `souffle_rafales`) est régulier donc prévisible ; il reste disponible mais n'est plus utilisé pour la présentation. Nouveaux cas `souffle_libre` (cercle ou huit) et `loin10_souffle` (devenu libre) : même mécanisme que les poussées au pied (le nœud n'ouvre qu'une fenêtre, n'applique rien ; consigne « SOUFFLER LIBREMENT … STOP » ; nombre de rafales demandé après l'essai ; `DIST=` obligatoire pour ces deux cas). Testé avec un nœud factice (fenêtres 5 à 13,7 s sur un cercle, 5 à 29,4 s et 12 à 27 s sur un huit ; comptage enregistré) ; **pas encore testé sur le robot**. Les instants des rafales sont datés après coup sur le log par l'estimateur de perturbation ; l'odométrie voit mal une force que les roues absorbent. |
| 08/12 | **Correction de `figures_presentation.py` (vue de dessus)** : sur les premières figures réelles du cercle, les traces des trois configurations paraissaient décalées de 6 à 9 cm du cercle de référence alors que les courbes d'écart (≤ 45 mm) étaient justes. Cause : chaque essai a **sa propre référence**, ancrée sur la pose du robot au lancement (`anchor:=robot`), et le robot n'était pas replacé exactement au même endroit ; la figure dessinait une seule référence. Les références sont maintenant superposées (déplacement rigide sur la pose de départ de la référence) ; la figure du départ décalé utilise le repère du robot de **chaque** essai. Testé sur des logs décalés volontairement (translation et rotation). Ajout de `diag_chocs.py` (instants réels des chocs logiciels d'un log : `w_sent − w_cmd > 0,5 rad/s`). Constat à expliquer sur les essais réels `chocs_fort` du cercle : une bosse d'écart de 22 à 28 mm avant le premier choc (5 s) pour « sans » et « FNTSM + observateur », absente pour FNTSM ; pour FNTSM + observateur l'estimation passe à −0,30 rad/s de 0,5 à 1,1 s (démarrage de l'observateur), ce qui est cohérent en ordre de grandeur ; pour « sans », cause non identifiée. |
| 08/12 | **Bosse avant le premier choc (suite)** : `diag_chocs.py` sur les trois essais `chocs_fort` du cercle donne `5.0-6.0 s, 9.0-10.0 s, 13.0-14.0 s`, état `TRACK` uniquement : les chocs logiciels sont corrects et **aucun n'est appliqué avant 5 s**. La bosse (22–28 mm entre 1 et 5 s) n'est donc pas due à la perturbation injectée. Ajout de `diag_bosse.py <dossier>` : pour chaque configuration, compare `nominal` et `chocs_fort` sur 0–5 s (consigne identique) : erreur max et instant, |xe|, |ye|, |phie|, estimation minimale de l'observateur, écart mesure/commande des roues. Testé sur logs jumeaux et avec une colonne `dh_w` synthétique. |
| 08/12 | **Démarrage tardif des roues (cause de la bosse)** : `diag_bosse.py` sur les essais réels du cercle : `nominal` (3 configs) et `chocs_fort` FNTSM ont un écart de départ normal (pic ≈ 25 mm à 0,2–0,4 s, retard de la boucle) ; `chocs_fort` « sans » et « FNTSM + observateur » ont un pic de 115–125 mm à 1,2 s avec un cap décalé de 20–23° (≈ `w_ref × 1 s`) : **le robot est resté quasi immobile ≈ 1 s alors que la référence avançait de ≈ 12 cm**, puis a rattrapé en 3–4 s. L'estimation de l'observateur à −0,30 rad/s (0,5–1,1 s) n'est donc **pas** un artefact propre à l'observateur (−0,06 rad/s dans l'essai nominal) : il réagit à un robot qui ne répond pas ; l'explication « démarrage de l'observateur » donnée plus haut est **retirée**. Moyennes et pics des chocs inchangés (fenêtre à partir de 5 s, écart ≈ 2–3 mm à 5 s). Cause probable, non prouvée : premières commandes `/cmd_vel` perdues tant que l'appariement DDS avec le robot n'est pas terminé. Correctif : `tracking_node.py` n'envoie aucune commande tant que `/cmd_vel` n'a pas d'abonné apparié (+ 0,5 s), repli après 5 s avec avertissement (sauvegarde `tracking_node.py.bak_sub`). `diag_bosse.py` affiche maintenant l'instant de démarrage des roues (> 0,7 s signalé). |
| 08/12 | **Huit complet (18 essais) et statistique des chocs du cercle** : `diag_bosse.py` (désormais sur tous les essais) : 0 démarrage > 0,7 s ; délais de démarrage des roues en deux groupes (0,20–0,25 s et 0,45–0,60 s), sans effet sur les chocs (fenêtre à partir de 5 s). Le délai plus long de `fntsm_dob` au huit n'est pas dû à la commande (identique à FNTSM jusqu'à 0,15 s) : côté robot/transport. **Chocs du cercle, 3 blocs aléatoires (n = 3 par config.)** : erreur loggée 20,7 / 15,2 / 10,1 mm (sans / FNTSM / FNTSM+obs.) ; variation par paires −26 % (FNTSM − sans), −51 % (obs. − sans), −34 % (obs. − FNTSM), 3/3 paires, IC95 excluant 0 ; ordre inchangé pour un âge de `/odom` supposé de 0, 40 et 80 ms (−17 à −26 %, −35 à −51 %, −22 à −34 %) ; agitation de la commande w : 0,029 / 0,038 / 0,054 rad/s par pas (l'observateur coûte plus d'activité). **Correction de `figures_presentation.py`** : l'écart « à la courbe » était calculé sur toute la trajectoire ; au croisement du huit le point le plus proche saute sur l'autre branche, d'où un décrochage artificiel à ≈ 15,7 s, un écart trop faible en fin d'essai (2,8 mm au lieu de 30 mm sur logs jumeaux) et un creux factice pendant le rattrapage du départ décalé. Le calcul se limite maintenant à la partie de la référence située à ± 3 s de l'instant courant (`ecart_trace_local`). Maximum inchangé, moyenne +0,1 à +0,3 mm sur logs jumeaux ; sans effet sur le cercle. `analyse_retour.ecart_trace` et les tableaux de `analyse_campagne.py` ne sont pas modifiés. À signaler : au huit, `loin10_souffle` avec observateur n'a presque pas ressenti le souffleur (écart ≤ 2,1 mm, bande de perturbation seulement en fin d'essai) : non comparable aux deux autres. |
| | **À faire** : éventuellement 3 répétitions de la seule cellule `chocs_moy`/FNTSM seul (essai à 13,4 mm dû à un événement isolé non expliqué, étudié le 03/12), l'ablation et le choc court (2a, 2b), les campagnes 2c à 2e aux gains d'origine si le temps le permet (la série de référence pour les chocs répétés est maintenant 2f, à 100 / 15), puis les perturbations physiques dont le souffleur (étape 10, aux gains 100 / 15, zone dégagée de tout meuble, rien d'autre sur le PC pendant les essais), puis le rapport |

---

## 14. Références

- H. Xie, J. Zheng, R. Chai, H. T. Nguyen, « Robust tracking control of a differential drive wheeled mobile robot
  using fast nonsingular terminal sliding mode », *Computers & Electrical Engineering*, 96, 2021, 107488
  (article imposé). Son résumé annonce une structure interne/externe, une boucle interne FNTSM qui rejette les
  perturbations en temps fini, et ne mentionne pas d'observateur de perturbation (texte complet à relire).
- Y. Kanayama, Y. Kimura, F. Miyazaki, T. Noguchi, « A stable tracking control method for an autonomous mobile
  robot », *IEEE ICRA*, 1990 (loi de suivi de la boucle externe).
- Documentation TurtleBot3 (ROBOTIS), ROS 2 Humble.

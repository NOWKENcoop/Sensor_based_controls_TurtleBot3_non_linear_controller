# Fiche de commandes — présentation (cercle, huit, perturbations, RViz, figures FR/EN)

Tout se fait dans `~/projet_fntsm/src/tb3_fntsm/scripts`. **Dans chaque terminal, deux lignes d'abord :**

```bash
source ~/projet_fntsm/env.sh          # ROS_DOMAIN_ID=47
cd ~/projet_fntsm/src/tb3_fntsm/scripts && source raccourcis.sh
```

**Règles de la journée**
- Le PC est **branché par câble au routeur**. Un seul robot, un seul nœud de suivi à la fois.
- **Ctrl+C = arrêt immédiat** (vitesse nulle). On ne soulève ni ne déplace le robot pendant un essai : Ctrl+C d'abord.
- RViz **ne commande jamais les moteurs** : il affiche (au plus, avec `--depart`, il envoie un message « départ » au nœud de suivi). Seul le nœud de suivi, lancé par le script de démonstration, commande le robot.
- Fichiers à avoir dans ce dossier (copier les nouvelles versions envoyées) : `run_campagne.sh`, `analyse_depart.py`, `figures_presentation.py`, `obs_hl.py`, `verif_lien.py`, `raccourcis.sh`, `rviz_suivi.py`, `tracking_node.py`.

---

## 0. PROTOCOLE v2 (depuis la remarque de l'encadrant du 10/12) : à utiliser pour les nouveaux essais et les nouvelles vidéos

1. Le robot démarre **toujours loin** de sa trajectoire de référence (`loin10`, décalage 10 cm devant et 10 cm à gauche, soit 14 cm, hors de la surface délimitée) ; le départ sur la trajectoire reste un essai personnel facultatif.
2. Trajectoire **agrandie** : variable `ECHELLE` (2 = rayon 0,60 m au cercle, `a` = 0,80 m au huit). L'ancienne taille est `ECHELLE=1`, gardée comme comparaison (dossiers `demo_cercle`, `demo_huit`).
3. Les figures tracent la perturbation **appliquée** et la perturbation **estimée** sur le même graphique.
4. Traits RViz encore plus fins (`--fin 0.3` par défaut) et RViz suit la taille : `python3 rviz_suivi.py --echelle 2`.

Zone libre à prévoir (le script l'affiche) : **1,8 m × 1,8 m au cercle, 2,0 m × 2,0 m au huit** (échelle 2) ; si la salle est trop petite, `ECHELLE=1.5` (1,5 m / 1,6 m). Un dossier = une échelle.

```bash
# T1
python3 rviz_suivi.py --echelle 2          # ajouter --vue haut pour la vue du dessus
# T2
ORDRE_FIXE=1 ENTREE=1 VIZ=1 ECHELLE=2 KY=100 KPHI=15 FORME=cercle TOURS=1 \
CASES="loin10 loin10_chocs loin10_pousse" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 1 v2_cercle
ORDRE_FIXE=1 ENTREE=1 VIZ=1 ECHELLE=2 KY=100 KPHI=15 FORME=huit TOURS=1 \
CASES="loin10 loin10_chocs loin10_pousse" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 1 v2_huit
# souffleur (distance DIST déjà choisie, voir §4) : ajouter le cas loin10_souffle dans CASES et DIST=<m> devant la commande
python3 analyse_campagne.py v2_cercle ; python3 analyse_campagne.py v2_huit
python3 figures_presentation.py --dossier v2_cercle v2_huit --langues fr en --source reel --sortie figures_presentation_v2
```

---

## 1. Mise en route (une fois, puis à chaque redémarrage du robot)

| Terminal | Commande | Résultat attendu |
|---|---|---|
| **T0 — ssh sur le robot** | `ssh ubuntu@192.168.0.200` puis `export TURTLEBOT3_MODEL=burger; export ROS_DOMAIN_ID=47; ros2 launch turtlebot3_bringup robot.launch.py` | bringup sans erreur, **le laisser tourner** |
| **T1 — RViz** | `python3 rviz_suivi.py` | RViz s'ouvre ; il attend le nœud de suivi (à lancer avant ou après) |
| **T2 — essais** | `controle` | « OK » : domaine 47, raccourcis chargés, aucun nœud de suivi ni publieur `/cmd_vel` qui traîne |
| T2 | `python3 verif_lien.py` | feu vert : ≥ 18 Hz et plus long trou ≤ 0,15 s (à refaire si on bouge le robot ou le PC) |

Variantes de T1 : `python3 rviz_suivi.py --vue haut` (vue du dessus, plus lisible pour les captures) ; `--fin 0.35` (traits plus fins).

---

## 2. Démonstration enchaînée (recommandé : un seul lancement par forme)

`ORDRE_FIXE=1` : ordre exactement celui écrit (tous les essais d'un cas à la suite, configuration par configuration) ; `ENTREE=1` : le script s'arrête **avant chaque essai** pour que vous replaciez le robot, lanciez la vidéo, annonciez la scène, puis appuyez sur **Entrée** ; `VIZ=1` : le nœud publie pour RViz (T1). Un tour de cercle = 15,7 s ; un passage du huit = 31,4 s.

**Le huit** (12 essais, environ 9 min d'essais) :
```bash
ORDRE_FIXE=1 ENTREE=1 VIZ=1 KY=100 KPHI=15 FORME=huit TOURS=1 \
CASES="nominal chocs_fort loin10 loin10_pousse" CONFIGS="sans fntsm fntsm_dob" \
bash run_campagne.sh 1 demo_huit
```

**Le cercle** (9 essais, environ 4 min d'essais) :
```bash
ORDRE_FIXE=1 ENTREE=1 VIZ=1 KY=100 KPHI=15 FORME=cercle TOURS=1 \
CASES="nominal chocs_fort souffle_rafales" CONFIGS="sans fntsm fntsm_dob" \
bash run_campagne.sh 1 demo_cercle
```

**Versions COMPLÈTES, avec le souffleur** (rafales à des instants **libres**, comme le vent ; la distance buse–robot doit avoir été choisie : §4) :
```bash
# Cercle : 9 essais, environ 4 min d'essais ; DIST est OBLIGATOIRE (le script refuse de partir sans)
DIST=<distance en m> ORDRE_FIXE=1 ENTREE=1 VIZ=1 KY=100 KPHI=15 FORME=cercle TOURS=1 \
CASES="nominal chocs_fort souffle_libre" CONFIGS="sans fntsm fntsm_dob" \
bash run_campagne.sh 1 demo_cercle

# Huit complet : 18 essais, environ 13 min d'essais ; DIST OBLIGATOIRE aussi
DIST=<distance en m> ORDRE_FIXE=1 ENTREE=1 VIZ=1 KY=100 KPHI=15 FORME=huit TOURS=1 \
CASES="nominal chocs_fort loin10 loin10_pousse souffle_libre loin10_souffle" CONFIGS="sans fntsm fntsm_dob" \
bash run_campagne.sh 1 demo_huit
```
Un dossier = une distance de souffleur (le script refuse d'en mélanger deux) ; la distance est écrite dans `souffleur_distance.txt`. Au huit, les 12 premiers essais sont sans souffleur : installer le souffleur à sa distance **pendant la pause** avant l'essai 13.

*Le cas `souffle_rafales` (une rafale toutes les 4 s à heure fixe) existe toujours mais n'est plus utilisé ici : il est régulier, donc prévisible.*

Ce que contiennent les cas :

| Cas | Ce que vous montrez | Qui perturbe |
|---|---|---|
| `nominal` | le suivi sans perturbation | personne |
| `chocs_fort` | chocs **logiciels** de +1,0 rad/s sur la vitesse angulaire, 1 s toutes les 4 s dès 5 s (3 sur le cercle, 7 sur le huit) ; anneau orange dans RViz | le nœud (appliqué à des instants connus) |
| `loin10` | **cercle et huit** : départ à 10 cm devant / 10 cm à gauche du début de la trajectoire, hors de la surface délimitée ; le robot la rejoint | personne |
| `loin10_chocs` | idem + **chocs logiciels** de +1,0 rad/s, 1 s toutes les 4 s **à partir de 12 s** (une fois la trajectoire rejointe) ; appliqués par le nœud sur la commande envoyée, **sans que la commande les connaisse** ; ils sont réguliers, donc seuls les cas poussées et souffleur sont vraiment aléatoires | le nœud |
| `loin10_pousse` | idem + **poussées au pied** de 12 à 27 s (ECHELLE=1), de 12 s jusqu'à 4 s avant la fin si ECHELLE≠1 | **vous, à des instants libres** (le nœud n'applique rien) |
| `souffle_libre` | **souffleur Makita**, cercle ou huit : la fenêtre « SOUFFLER LIBREMENT » s'ouvre à 5 s et se ferme à STOP (cercle : 13,7 s ; huit : 29,4 s) ; **rafales irrégulières, à des instants libres** | **vous, au souffleur** (le nœud n'applique rien) |
| `loin10_souffle` | départ décalé de 10 cm + souffleur, fenêtre de 12 à 27 s (ECHELLE=1) ou jusqu'à 4 s avant la fin, rafales libres ; `DIST` obligatoire | **vous, au souffleur** (le nœud n'applique rien) |

Bien lire l'écran du script à chaque essai :
- `loin10*` : « Robot sur son repère de départ… » — replacer le robot sur sa marque, **ne plus y toucher** après le lancement (la trajectoire est ancrée sur la pose du robot au lancement du nœud).
- `loin10_pousse` : « POUSSER : fenêtre ouverte (12 à 27 s) » puis « STOP : fin des poussées ». À la fin, le script demande **combien de poussées** vous avez données (le noter, il l'écrit dans `poussees.csv`).
- `souffle_rafales` : un bip + « SOUFFLER : rafale k » à chaque rafale.

**Refaire une scène ratée** : déplacer son fichier, puis relancer **exactement la même commande**. Le script saute les essais déjà complets et ne refait que le manquant.
```bash
mkdir -p demo_huit/rates && mv demo_huit/chocs_fort__fntsm__01.csv demo_huit/rates/
# puis la même commande ORDRE_FIXE=1 ENTREE=1 ... bash run_campagne.sh 1 demo_huit
```

---

## 3. Protocole des poussées au pied (cas `loin10_pousse`)

Le superviseur demande des perturbations **aléatoires et indépendantes de la commande**, plusieurs fois sur un passage.
1. **Avant le signal** : rester à plus de 50 cm du robot et ne pas le toucher.
2. **À « POUSSER »** (12 s de suivi) : donner **4 à 6 poussées**, à des instants de votre choix, **jamais deux à moins de 2 s**, de manière à ce que la commande ne puisse pas les prévoir.
3. **À « STOP »** (27 s) : cesser de pousser, ne pas toucher au robot, saisir le nombre de poussées.
4. La force n'est pas mesurée : l'analyse détecte les poussées **après coup** dans le log (estimation de la perturbation par le robot lui-même). Les figures disent « perturbation ressentie par le robot (estimée) », pas « force mesurée ».

---

### Protocole des rafales du souffleur (`souffle_libre`, `loin10_souffle`)
1. **Avant le signal** : rester à plus de 50 cm du robot, souffleur à la distance retenue, jet à environ 10 cm du sol, visé sur le robot.
2. **Pendant la fenêtre** : des rafales de **0,5 à 2 s**, **à des instants et avec des durées irréguliers**, jamais deux à moins de 2 s ; ne pas tomber dans un rythme régulier (si besoin, une seconde personne décide au hasard quand souffler). Le nœud n'applique rien et ne prévoit rien : les instants sont datés après coup sur le log.
3. **À « STOP »** : cesser de souffler, saisir le nombre de rafales données.
4. Même personne, même souffleur, même distance à chaque essai.

## 4. Souffleur Makita — à régler avant de filmer

**La distance buse–robot n'est pas encore choisie**, et vos observations (aucun effet à partir de 1,5 m, effet fort et incontrôlé à 5 cm ou moins) ne suffisent pas à la fixer. Ne pas filmer le souffleur avant d'avoir fait ceci :

1. **Force sans le robot** : pendule (masse 1 kg portant une plaque rigide de 14 × 19 cm, suspendue à 1 m), gâchette à fond, lire le déplacement horizontal x de la plaque : F = m g x / √(L² − x²), L = 1 m. À quelques distances ; **noter la force mesurée** (c'est elle qui va dans le rapport).
2. **Test de glissement à l'arrêt** : robot placé au centre, bringup lancé, **aucun nœud de suivi**. Marquer les roues, souffler 2 s à fond à 1,5 m, puis rapprocher la buse **par paliers de 25 cm** en soufflant 2 s à chaque palier. S'arrêter au premier palier où le robot se déplace de quelques centimètres : c'est la distance à retenir. La règle « jamais en dessous de 1,5 m » du README datait d'avant votre constat d'effet nul à 1,5 m : **à valider avec l'encadrant avant de descendre en dessous**.
3. **Essai pilote** (un cercle, FNTSM + observateur), puis la démonstration :
```bash
# cercle : pas de distance à déclarer (déjà dans la démonstration du §2)
# huit, départ décalé + souffleur : DIST obligatoire (en mètres), un dossier = une distance
DIST=<distance retenue> ORDRE_FIXE=1 ENTREE=1 VIZ=1 KY=100 KPHI=15 FORME=huit TOURS=1 \
CASES="loin10_souffle" CONFIGS="sans fntsm fntsm_dob" bash run_campagne.sh 1 demo_huit_souffle
```
Attention : l'odométrie voit mal une force que l'adhérence des roues absorbe. **Sur les courbes, un souffleur sans effet visible ne prouve pas qu'il n'y a pas de perturbation.**

---

## 5. Une scène isolée, sans le script de démonstration

Pour répéter une prise de vue **sans le robot** (le bringup ne doit pas tourner) :
```bash
python3 rviz_suivi.py --previsu --campagne chocs_fort:fntsm_dob:huit            # jumeau numérique à la place du robot
python3 rviz_suivi.py --rejouer demo_huit/chocs_fort__fntsm_dob__01.csv --campagne chocs_fort:fntsm_dob:huit   # rejoue un log RÉEL
```
Le rejeu permet aussi de **refaire une capture RViz ratée après coup**, à partir du log réel.

Départ sur signal (vous contrôlez le démarrage ; RViz envoie un seul message `/tracking/go`, pas de commande moteur) :
```bash
# T1
python3 rviz_suivi.py --depart
# T2 (exemple : huit, FNTSM + observateur, souffleur signalé) ; Entrée dans T1 quand tout est prêt
python3 tracking_node.py --ros-args $HUIT2 $AVEC $BLANC -p duration:=31.4 -p log_path:=essai_souffleur.csv $VIZ
```
`$CERCLE2` / `$HUIT2` : forme et gains ; `$SANS` `$FNTSM` `$AVEC` : boucle interne ; `$FORT` : chocs logiciels forts ; `$BLANC` : signal seul ; `$LOIN10` : départ décalé ; **toujours** `-p duration:=15.7` (cercle) ou `-p duration:=31.4` (huit) pour un seul tour.

---

## 6. Captures RViz et vidéos réelles

**Par scène, trois captures RViz** (nom : `rviz_<forme>_<cas>_<config>_<moment>.png`) :
- `debut` : dans les 2 s qui suivent Entrée (trajectoire bleue, robot) ;
- `milieu` : **pendant une perturbation** (anneau orange autour du robot) ;
- `fin` : trace rouge complète sur la trajectoire bleue.
Plus simple : **enregistrer l'écran** pendant l'essai et extraire les images ensuite ; sinon rejouer le log (§5).

**Vidéo réelle** (nom : `video_<forme>_<cas>_<config>.mp4`, mêmes noms de cas et de configuration que les fichiers `.csv`) :
- caméra **fixe** (trépied), même cadrage pour toutes les scènes, robot et zone entiers dans l'image ; la lancer **avant** d'appuyer sur Entrée ;
- une **feuille avec le nom de la scène** filmée 2 s avant chaque prise (le script ne fige pas l'ordre, mais vous reconnaîtrez les prises) ;
- pour les poussées et le souffleur, filmer aussi **la personne qui pousse** (sinon on ne comprend pas la perturbation) ;
- mesure directe par vidéo du dessus : `analyse_video.py` (voir le README, « Mesure directe : smartphone au-dessus de la zone »).

**Ce que je peux faire avec vos captures** : choisir celles qui vont avec chaque figure, rédiger les légendes FR/EN et l'ordre des diapositives. Envoyez-les avec les noms ci-dessus.

---

## 7. Figures et chiffres, en français et en anglais

Après les essais (sur le PC qui a les vrais logs) :
```bash
python3 -c "import matplotlib, numpy; print(matplotlib.__version__)"        # matplotlib 3.5 ou plus ; si erreur : pip3 install --user matplotlib numpy
python3 figures_presentation.py --dossier demo_cercle demo_huit --serie campagne_loin --sortie figures_presentation
python3 analyse_depart.py --dossier campagne_loin          # les tableaux chiffrés de la série de 30 essais
```
Options : `--langues fr` (une seule langue) ; `--dossier demo_huit` seul ; `--source sim` pour des logs de **simulation** (la mention « essais réels » devient « simulation »).

Fichiers produits dans `figures_presentation/` (un `_fr.png` et un `_en.png` pour chacun, 200 dpi, fond blanc) :

| Fichier | Ce qu'il montre | Où dans la présentation |
|---|---|---|
| `fig_<dossier>_<cas>_<langue>.png` | vue de dessus (référence + trace de chaque configuration) et écart à la trajectoire au cours du temps, une ligne par configuration ; **bandes grises** = perturbation appliquée (chocs) ou ressentie (poussées, souffleur) | une diapositive par cas |
| `fig_<dossier>_<cas>_observateur_<langue>.png` | perturbation estimée par l'observateur et écart qui en résulte (FNTSM + observateur) | explication de l'observateur |
| `fig_<dossier>_depart_<langue>.png` | rejoindre la trajectoire depuis le départ décalé de 10 cm : temps pour rester sous 10 mm et trajet du robot | diapositive « départ décalé » |
| `fig_<dossier>_synthese_<langue>.png` | écart moyen et maximal par cas et par configuration | synthèse |
| `fig_serie_<langue>.png` | **la série de 30 essais** : écart moyen pendant la fenêtre de perturbation (essais avec/sans poussées) et plus grand écart après chaque poussée | **les chiffres à citer** |
| `donnees_*.csv` | les nombres tracés (point décimal), pour un tableur | annexes |

Couleurs identiques partout : **bleu = sans boucle interne, orange = FNTSM, vert = FNTSM + observateur**.

**Ce qu'il faut dire honnêtement à l'oral**
- Les essais de démonstration sont **un essai par configuration** : ils **illustrent**, ils ne démontrent pas. Les chiffres à citer viennent de la **série répétée** (`fig_serie_*`) et de `analyse_depart.py --dossier`.
- L'écart est mesuré par l'odométrie du robot : **ce que le robot croit**, pas le sol. Une force absorbée par l'adhérence des roues n'apparaît pas.
- Poussées et souffleur : le robot estime lui-même la perturbation ; la force n'est pas mesurée.
- L'estimation de l'observateur est **plafonnée à ±0,30 rad/s** : lors de chocs de +1,0 rad/s, la courbe d'estimation plafonne (ligne pointillée de la figure « observateur »). C'est une limite de réglage, à ne pas présenter comme une mesure de la perturbation.
- Un essai de la série (`loin10_pousse__sans__01`) a un départ perturbé dont la cause n'est pas identifiée ; il est gardé et signalé.

---

## 8. Ordre conseillé de la journée

1. Mise en route (§1), `controle`, `verif_lien.py`.
2. **Cercle** (≈ 10 min avec les pauses) : `nominal`, `chocs_fort`, `souffle_rafales` — *après* avoir réglé la distance du souffleur (§4) ; sinon retirer `souffle_rafales` de `CASES`.
3. **Huit** (≈ 20 min avec les pauses) : `nominal`, `chocs_fort`, `loin10`, `loin10_pousse`.
4. Vérifier que chaque essai existe : `ls demo_cercle/*__*.csv | wc -l` doit donner **9**, et `ls demo_huit/*__*.csv | wc -l` **12**.
5. Générer les figures (§7) ; m'envoyer les figures **et** vos captures si vous voulez les légendes.

## 9. Dépannage

| Symptôme | Remède |
|---|---|
| « un tracking_node tourne déjà » | `pkill -INT -f tracking_node.py`, puis `controle` |
| RViz vide | `echo $ROS_DOMAIN_ID` doit afficher 47 ; relancer `python3 rviz_suivi.py` avant l'essai |
| Le script attend « la liaison » | `verif_lien.py` rouge : rapprocher le robot du routeur, vérifier le câble du PC |
| Essai interrompu (Ctrl+C, `/odom` figé) | le log est rangé dans `<dossier>/incidents/`, jamais compté ; relancer la même commande refait l'essai |
| `loin10 … refusé` sur le cercle | normal : `loin10*` ne se fait que sur le huit (le point décalé de 10 cm / 10 cm serait **dans** le cercle) |

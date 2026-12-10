#!/usr/bin/env bash
# run_campagne.sh - campagne d'essais REPETES sur le robot, ordre aleatoire, reprise possible.
#
# A lancer depuis le dossier des scripts (celui de tracking_node.py), apres  source ~/projet_fntsm/env.sh
#   bash run_campagne.sh                       # campagne essentielle : 4 cas x 3 configs x 5 blocs = 60 essais (~1 h)
#   bash run_campagne.sh 3                     # 3 blocs seulement (36 essais, ~40 min)
#   CASES="gain_w biais_w" CONFIGS="sans fntsm fntsm_dob dob" ./run_campagne.sh 5 campagne_B
#   DRY=1 bash run_campagne.sh 1               # affiche les commandes sans lancer le robot
#   PAUSE=0 ./run_campagne.sh               # pas de pause entre les blocs
#   TOURS=1 ./run_campagne.sh ...            # UN SEUL tour du cercle (15,7 s) ou UN SEUL huit (31,4 s) par essai (defaut : 3 tours / 2 huits) ; un dossier = un nombre de tours
#   LIEN=0 ./run_campagne.sh ...             # sans la verification de la liaison /odom avant chaque essai (verif_lien.py ; defaut : verification)
#   VIZ=1 ./run_campagne.sh ...              # le noeud publie pour RViz (python3 rviz_suivi.py dans un autre terminal ; ne commande pas le robot)
#   FORME=huit CASES="chocs_w nominal" ./run_campagne.sh 3 campagne_huit   # LE HUIT au lieu du cercle (2 huits, 62,8 s, zone libre 1,2 m x 1,2 m)
#                                           # un dossier ne melange pas les formes : il en garde la trace dans <dossier>/forme.txt
#   KY=100 KPHI=15 CASES="chocs_fort" ./run_campagne.sh 3 campagne_g100     # gains de la boucle EXTERNE (Kanayama) plus forts : le robot revient plus
#                                           # vite sur la trajectoire apres chaque choc (defaut : KY=30 KPHI=6, gains d'origine) ; un dossier = un jeu de gains
#                                           # (gains.txt) ; ne comparer les configurations (sans, fntsm, ...) qu'AVEC LES MEMES gains
#   ORDRE_FIXE=1 ENTREE=1 ...               # DEMONSTRATION : pas de melange aleatoire (ordre = CASES puis CONFIGS, tel qu'ecrit) et une pause AVANT chaque essai
#                                           # (« Entree pour lancer ») pour replacer le robot, lancer la video, annoncer la scene
#   ECHELLE=2 ...                           # TRAJECTOIRE PLUS GRANDE (remarque de l'encadrant) : cercle de rayon 0,30 m x ECHELLE, huit de a = 0,40 m x ECHELLE ;
#                                           # la vitesse reste 0,12 m/s, donc un tour dure 15,7 s x ECHELLE (cercle) et un huit 31,4 s x ECHELLE ; defaut 1 = taille des essais
#                                           # precedents ; un dossier = une taille (echelle.txt). ECHELLE=2 : zone libre ~1,8 m (cercle) et ~2,0 m (huit)
#   SOL=1 CASES="tapis" ./run_campagne.sh 3 campagne_tapis   # etape 10 : apres CHAQUE essai, le script demande
#                                           # l'ecart mesure au sol (mm), l'ecrit dans ecarts_sol.csv, puis attend
#                                           # que le robot soit replace sur son repere de depart
#
# Cas      : nominal | biais_w | gain_w | gain_v | choc_w        (perturbations injectees par logiciel)
#            choc_w02                                            (choc de 0,2 s, duree de l'article)
#            chocs_w | rafales_w                                 (perturbation REPETEE pendant le parcours : 11 chocs de 0,3 rad/s x 0,4 s
#                                                                 toutes les 4 s | 9 rafales de 0,1 rad/s x 1,5 s toutes les 5 s, des 5 s)
#            chocs_moy | chocs_fort                              (chocs REPETES PLUS FORTS, visibles dans RViz : +0,6 rad/s | +1,0 rad/s sur w pendant 1 s,
#                                                                 toutes les 4 s des 5 s ; "fort" : jusqu'a ~10 cm d'ecart sans boucle interne)
#            souffle_rafales                                     (souffleur Makita tenu a la main : le noeud SIGNALE 11 rafales de 1 s
#                                                                 toutes les 4 s, n'applique rien ; chaque signal est recopie dans CE terminal
#                                                                 avec un bip ">>> SOUFFLER : rafale k" ; anneau orange dans RViz avec VIZ=1)
#            souffle_libre                                       (souffleur Makita, rafales a des instants LIBRES et irregulieres, comme le vent : le noeud n'ouvre qu'une
#                                                                 fenetre « SOUFFLER LIBREMENT ... STOP » de 5 s a (duree - 2 s), n'applique rien ; DIST=<distance en m> obligatoire ;
#                                                                 cercle ou huit ; le nombre de rafales est demande apres l'essai -> poussees.csv)
#            loin10 | loin10_chocs | loin10_pousse | loin10_souffle   (DEPART DECALE, etape 10 bis, HUIT OU CERCLE : le robot demarre a 10 cm devant et 10 cm a gauche
#                                                                 du debut de sa trajectoire, HORS de la surface delimitee par la trajectoire, et la rejoint ; mode article.
#                                                                 loin10_chocs : en plus, chocs LOGICIELS de +1,0 rad/s, 1 s toutes les 4 s, a partir de 12 s (apres le rattrapage).
#                                                                 loin10 : rien d'autre. loin10_pousse : en plus, POUSSEES AU PIED de 12 a 27 s, a des instants
#                                                                 libres (le noeud signale seulement l'ouverture de la fenetre, rien n'est applique).
#                                                                 loin10_souffle : en plus, souffleur Makita a des instants LIBRES de 12 a 27 s (fenetre signalee ;
#                                                                 DIST=<distance en m> obligatoire : le robot doit etre replace sur son repere AVANT CHAQUE essai.
#                                                                 FORME=huit TOURS=1 CASES="loin10 loin10_pousse" ./run_campagne.sh 5 campagne_loin)
#            charge | tapis | seuil | souffle | poussee          (perturbations PHYSIQUES, etape 10 : mettre en place
#            la perturbation AVANT de lancer, un seul cas physique par lancement :  CASES="tapis" ./run_campagne.sh 3 camp_tapis)
# Configs  : sans | ff | fntsm | dob | fntsm_dob   (inner_loop du noeud ; sans = aucune boucle interne)
# Un BLOC = un essai de chaque (cas, config), dans un ordre melange (limite l'effet de la derive : batterie,
# sol, temperature). L'analyse compare les configurations d'un meme bloc par paires.
# Fichiers : <dossier>/<cas>__<config>__<bloc>.csv ; un essai deja fait n'est pas refait (relancer = reprendre).
# Arret : Ctrl+C -> le noeud envoie une vitesse nulle puis le script s'arrete ; l'essai en cours est range dans <dossier>/incidents/
#   (jamais compte comme fait). NE JAMAIS soulever ni deplacer le robot pendant un essai : faire Ctrl+C.
# Securite : si /odom se fige en cours d'essai (odom_timeout, 1 s), le noeud arrete le robot et sort avec le code 3 ;
#   le script garde le log dans <dossier>/incidents/ et s'arrete (code 3). 2 echecs de suite : arret aussi (code 4).
set -u
N=${1:-5}
OUT=${2:-campagne}
CASES=${CASES:-"nominal biais_w gain_w gain_v"}
CONFIGS=${CONFIGS:-"sans fntsm fntsm_dob"}
PAUSE=${PAUSE:-1}
DRY=${DRY:-0}
GAP=${GAP:-6}                       # s d'attente apres chaque essai (le robot s'arrete, la pose se stabilise)
SOL=${SOL:-0}                       # 1 : invite a saisir l'ecart de fermeture mesure au sol apres chaque essai
ORDRE_FIXE=${ORDRE_FIXE:-0}         # 1 : ordre des essais = CASES puis CONFIGS tel qu'ecrit (demonstration) ; 0 : melange aleatoire dans chaque bloc (campagne)
ENTREE=${ENTREE:-0}                 # 1 : pause « Entree pour lancer » avant CHAQUE essai (demonstration : replacer le robot, lancer la video) ; les cas loin10* la font toujours
LIEN=${LIEN:-1}                     # 1 : avant CHAQUE essai, verif_lien.py mesure la liaison /odom (>= 18 Hz, trou <= 0,15 s) et attend qu'elle soit bonne ; 0 : sans
TTY_DEV=${TTY_DEV:-/dev/tty}        # clavier pour les questions du script (change seulement pour les tests)
VIZ=${VIZ:-0}                       # 1 : le noeud publie /tracking/config et /tracking/state (rviz_suivi.py, lance dans un autre terminal,
                                    #     montre alors le robot, la trace et, pour souffle_rafales, l'anneau orange SOUFFLER MAINTENANT)
DIST=${DIST:-}                      # loin10_souffle : distance buse-robot (m) choisie a l'essai par paliers ; un dossier = une distance (souffleur_distance.txt)
FORME=${FORME:-cercle}              # cercle | huit
TOURS=${TOURS:-}                    # nombre de tours (cercle, 15,7 s chacun) ou de huits (31,4 s chacun) par essai ; defaut : 3 (cercle) / 2 (huit)
ECHELLE=${ECHELLE:-1}               # taille de la trajectoire : 1 = celle des essais precedents ; 2 = deux fois plus grande (voir l'en-tete)
KY=${KY:-30.0}                      # gain ky de la boucle externe (Kanayama) : rattrapage de l'ecart lateral
KPHI=${KPHI:-6.0}                   # gain kphi : rattrapage de l'ecart de cap
for g in KY KPHI; do                # rclpy refuse un entier pour un parametre decimal : 100 -> 100.0
  v="${!g}"
  [[ "$v" =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "$g = '$v' : un nombre positif est attendu (ex. $g=100)"; exit 2; }
  [[ "$v" == *.* ]] || printf -v "$g" '%s.0' "$v"
done

ECHELLE=${ECHELLE//,/.}
if ! [[ "$ECHELLE" =~ ^[0-9]+(\.[0-9]+)?$ ]] || ! awk -v e="$ECHELLE" 'BEGIN{exit !(e >= 0.5 && e <= 3)}'; then
  echo "ECHELLE = '$ECHELLE' : un nombre entre 0,5 et 3 est attendu (1 = taille d'origine, 2 = deux fois plus grande)"; exit 2
fi
ECHELLE=$(awk -v e="$ECHELLE" 'BEGIN{printf "%g", e}')

if [ "$DRY" != "1" ]; then
  if [ "${ROS_DOMAIN_ID:-}" != "47" ]; then
    echo "ROS_DOMAIN_ID = '${ROS_DOMAIN_ID:-}' : faire  source ~/projet_fntsm/env.sh  dans ce terminal (domaine 47)."; exit 1
  fi
  [ -f tracking_node.py ] || { echo "tracking_node.py introuvable : se placer dans le dossier des scripts."; exit 1; }
fi
case "$FORME" in cercle|huit) ;; *) echo "FORME inconnue : '$FORME' (attendu : cercle ou huit)"; exit 2 ;; esac
mkdir -p "$OUT"
# un dossier = une seule forme (l'analyse compare les configurations d'un meme cas : melanger cercle et huit la fausserait)
FORME_DOSSIER=""
if [ -s "$OUT/forme.txt" ]; then FORME_DOSSIER=$(cat "$OUT/forme.txt")
elif ls "$OUT"/*__*__*.csv > /dev/null 2>&1; then FORME_DOSSIER=cercle; fi        # anciens dossiers (sans forme.txt) : cercle
if [ -n "$FORME_DOSSIER" ] && [ "$FORME_DOSSIER" != "$FORME" ]; then
  echo "$OUT contient deja des essais du $FORME_DOSSIER : choisir un autre dossier pour le $FORME."; exit 1
fi
GAINS="ky=$KY kphi=$KPHI"
GAINS_DOSSIER=""
if [ -s "$OUT/gains.txt" ]; then GAINS_DOSSIER=$(cat "$OUT/gains.txt")
elif ls "$OUT"/*__*__*.csv > /dev/null 2>&1; then GAINS_DOSSIER="ky=30.0 kphi=6.0"; fi    # anciens dossiers (sans gains.txt) : gains d'origine
if [ -n "$GAINS_DOSSIER" ] && [ "$GAINS_DOSSIER" != "$GAINS" ]; then
  echo "$OUT contient deja des essais avec $GAINS_DOSSIER (ici : $GAINS) : choisir un autre dossier, ou les memes gains (KY=... KPHI=...)."; exit 1
fi
if [ "$DRY" != "1" ]; then echo "$FORME" > "$OUT/forme.txt"; echo "$GAINS" > "$OUT/gains.txt"; fi

if [ "$FORME" = "huit" ]; then PER0=31.4; TOURS_DEF=2; else PER0=15.7; TOURS_DEF=3; fi
PER=$(awk -v p="$PER0" -v e="$ECHELLE" 'BEGIN{printf "%.1f", p * e}')      # la vitesse reste 0,12 m/s : la periode croit comme la taille
TOURS=${TOURS:-$TOURS_DEF}
[[ "$TOURS" =~ ^[1-9][0-9]*$ ]] || { echo "TOURS = '$TOURS' : un entier >= 1 est attendu (ex. TOURS=1 : un seul tour du cercle, ou un seul huit)"; exit 2; }
DUR=$(awk -v p="$PER" -v n="$TOURS" 'BEGIN{printf "%.1f", p * n}')      # 15,7 s par tour (cercle), 31,4 s par huit : 47,1 s = 3 tours, 62,8 s = 2 huits
TMO=$(awk -v d="$DUR" 'BEGIN{t = d + 60; if (t < 150) t = 150; printf "%d", t}')                  # delai maximal d'un essai (s)
MINL=$(awk -v d="$DUR" 'BEGIN{printf "%d", d * 20 * 0.6}')                # lignes de log minimales d'un essai complet (20 Hz) : en dessous, essai non compte
# un dossier = un nombre de tours (l'analyse compare les configurations entre elles : melanger 1 et 3 tours la fausserait)
TOURS_DOSSIER=""
if [ -s "$OUT/tours.txt" ]; then TOURS_DOSSIER=$(cat "$OUT/tours.txt")
elif ls "$OUT"/*__*__*.csv > /dev/null 2>&1; then TOURS_DOSSIER=$TOURS_DEF; fi        # anciens dossiers (sans tours.txt) : 3 tours / 2 huits
if [ -n "$TOURS_DOSSIER" ] && [ "$TOURS_DOSSIER" != "$TOURS" ]; then
  echo "$OUT contient deja des essais de $TOURS_DOSSIER tour(s) (ici : TOURS=$TOURS) : choisir un autre dossier, ou le meme nombre de tours."; exit 1
fi
if [ "$DRY" != "1" ]; then echo "$TOURS" > "$OUT/tours.txt"; fi
# un dossier = une taille de trajectoire (comparer des essais de tailles differentes dans un meme tableau la fausserait)
ECH_DOSSIER=""
if [ -s "$OUT/echelle.txt" ]; then ECH_DOSSIER=$(cat "$OUT/echelle.txt")
elif ls "$OUT"/*__*__*.csv > /dev/null 2>&1; then ECH_DOSSIER=1; fi                      # anciens dossiers (sans echelle.txt) : taille d'origine
if [ -n "$ECH_DOSSIER" ] && [ "$ECH_DOSSIER" != "$ECHELLE" ]; then
  echo "$OUT contient deja des essais a l'echelle $ECH_DOSSIER (ici : ECHELLE=$ECHELLE) : choisir un autre dossier, ou la meme echelle."; exit 1
fi
if [ "$DRY" != "1" ]; then echo "$ECHELLE" > "$OUT/echelle.txt"; fi

if [ "$FORME" = "huit" ]; then
  # 2 huits exacts (62,8 s = 2 x 31,4 s) : le robot revient a son point de depart (anchor:=robot) ; a = 0,4 m, W = 0,2 rad/s (etape 7)
  A_HUIT=$(awk -v e="$ECHELLE" 'BEGIN{printf "%.3f", 0.4 * e}'); W_HUIT=$(awk -v e="$ECHELLE" 'BEGIN{printf "%.4f", 0.2 / e}')
  B="-p traj:=eight -p anchor:=robot -p a:=$A_HUIT -p W:=$W_HUIT -p ky:=$KY -p kphi:=$KPHI -p rate:=20.0 -p duration:=$DUR -p quant_mode:=sd -p log_extra:=true"
  DUREE_ESSAI=$(awk -v d="$DUR" 'BEGIN{printf "%d", d + 15.5}'); ZONE="huit de 0,8 m + 0,5 m de marge (zone libre 1,2 m x 1,2 m)"
  if [ "$ECHELLE" != "1" ]; then ZL=$(awk -v e="$ECHELLE" 'BEGIN{z = int((0.74 * e + 0.5) * 10 + 0.999) / 10; printf "%.1f", z}' | tr . ,); ZONE="huit a l'echelle $ECHELLE (a = $A_HUIT m) : zone libre ${ZL} m x ${ZL} m, robot et lanceur compris"; fi
else
  # 3 tours exacts (47,1 s) : le robot revient a son point de depart (anchor:=robot), l'arene ne derive pas
  RAYON=$(awk -v e="$ECHELLE" 'BEGIN{printf "%.3f", 0.3 * e}')
  B="-p traj:=circle -p anchor:=robot -p radius:=$RAYON -p v_ref:=0.12 -p ky:=$KY -p kphi:=$KPHI -p rate:=20.0 -p duration:=$DUR -p quant_mode:=sd -p log_extra:=true"
  DUREE_ESSAI=$(awk -v d="$DUR" 'BEGIN{printf "%d", d + 15.5}'); ZONE="cercle de 0,6 m + 0,5 m de marge"
  if [ "$ECHELLE" != "1" ]; then ZL=$(awk -v e="$ECHELLE" 'BEGIN{z = int((0.6 * e + 0.6) * 10 + 0.999) / 10; printf "%.1f", z}' | tr . ,); ZONE="cercle a l'echelle $ECHELLE (R = $RAYON m) : zone libre ${ZL} m x ${ZL} m, robot et lanceur compris"; fi
fi
F="-p corr_tau:=0.2 -p dvd_tau:=0.3"
T1_LIBRE=$(awk -v d="$DUR" 'BEGIN{printf "%.1f", d - 2.0}')    # souffle_libre : fenetre ouverte de 5 s a (duree - 2 s)
if [ "$ECHELLE" = "1" ]; then T1_LOIN=27.0; else T1_LOIN=$(awk -v d="$DUR" 'BEGIN{printf "%.1f", d - 4.0}'); fi    # loin10_pousse / souffle : fenetre de 12 s a 27 s (taille d'origine) ou a (duree - 4 s)
LOIN="-p mode:=article -p start_dx:=0.10 -p start_dy:=0.10"    # depart decale (anchor:=robot) : debut de trajectoire a 10 cm devant et 10 cm a gauche du robot

case_args() {
  case "$1" in
    nominal|charge|tapis|seuil|souffle|poussee) echo "" ;;
    biais_w) echo "-p pert_w_bias:=0.06 -p pert_t0:=10.0 -p pert_t1:=25.0" ;;
    gain_w)  echo "-p pert_w_gain:=0.8 -p pert_t0:=10.0 -p pert_t1:=1000.0" ;;
    gain_v)  echo "-p pert_v_gain:=0.8 -p pert_t0:=10.0 -p pert_t1:=1000.0" ;;
    choc_w)  echo "-p pert_w_bias:=0.3 -p pert_t0:=15.0 -p pert_t1:=15.6" ;;
    choc_w02) echo "-p pert_w_bias:=0.3 -p pert_t0:=15.0 -p pert_t1:=15.2" ;;     # choc de 0,2 s = duree de l'article
    # perturbations REPETEES pendant le parcours (a partir de 5 s) : 11 chocs / 9 rafales
    chocs_w)   echo "-p pert_w_bias:=0.3 -p pert_t0:=5.0 -p pert_t1:=1000.0 -p pert_period:=4.0 -p pert_on:=0.4" ;;   # chocs courts
    rafales_w) echo "-p pert_w_bias:=0.1 -p pert_t0:=5.0 -p pert_t1:=1000.0 -p pert_period:=5.0 -p pert_on:=1.5" ;;   # rafales longues
    # chocs repetes PLUS FORTS (la limite du noeud sur pert_w_bias est +/-1,0 rad/s) : 1 s toutes les 4 s
    chocs_moy)  echo "-p pert_w_bias:=0.6 -p pert_t0:=5.0 -p pert_t1:=1000.0 -p pert_period:=4.0 -p pert_on:=1.0" ;;
    chocs_fort) echo "-p pert_w_bias:=1.0 -p pert_t0:=5.0 -p pert_t1:=1000.0 -p pert_period:=4.0 -p pert_on:=1.0" ;;
    # souffleur Makita tenu a la main : le noeud SIGNALE les rafales (SOUFFLER ...), il n'applique rien
    souffle_rafales) echo "-p pert_cue:=true -p pert_t0:=5.0 -p pert_t1:=1000.0 -p pert_period:=4.0 -p pert_on:=1.0" ;;
    # souffleur Makita, rafales a des instants LIBRES (irregulieres, comme le vent) : le noeud n'ouvre qu'une FENETRE (SOUFFLER LIBREMENT ... STOP), n'applique rien
    souffle_libre)  echo "-p pert_cue:=true -p pert_t0:=5.0 -p pert_t1:=$T1_LIBRE" ;;
    # depart decale (huit) : le robot est a 10,1 cm de la trajectoire, HORS de la surface ; sans perturbation / poussees au pied / souffleur
    loin10)         echo "$LOIN" ;;
    loin10_chocs)   echo "$LOIN -p pert_w_bias:=1.0 -p pert_t0:=12.0 -p pert_t1:=1000.0 -p pert_period:=4.0 -p pert_on:=1.0" ;;   # chocs logiciels +1,0 rad/s, 1 s toutes les 4 s, a partir de 12 s (apres le rattrapage)
    loin10_pousse)  echo "$LOIN -p pert_cue:=true -p pert_t0:=12.0 -p pert_t1:=$T1_LOIN" ;;                                # fenetre de poussees ouverte de 12 s a T1_LOIN
    loin10_souffle) echo "$LOIN -p pert_cue:=true -p pert_t0:=12.0 -p pert_t1:=$T1_LOIN" ;;                                # souffleur a des instants LIBRES : fenetre ouverte de 12 s a T1_LOIN
    *) echo "cas inconnu: $1" >&2; exit 2 ;;
  esac
}
cfg_args() {
  case "$1" in
    sans)      echo "-p inner_loop:=none" ;;
    ff)        echo "-p inner_loop:=ff -p dvd_tau:=0.3" ;;
    fntsm)     echo "-p inner_loop:=fntsm $F" ;;
    dob)       echo "-p inner_loop:=dob -p dvd_tau:=0.3 -p dob_tau:=0.3" ;;
    fntsm_dob) echo "-p inner_loop:=fntsm_dob $F -p dob_tau:=0.3" ;;
    *) echo "config inconnue: $1" >&2; exit 2 ;;
  esac
}

for c in $CASES; do case_args "$c" > /dev/null || exit 2; done
for k in $CONFIGS; do cfg_args "$k" > /dev/null || exit 2; done
# Les cas loin10* (depart decale de 10 cm devant / 10 cm a gauche) se font sur le HUIT et sur le CERCLE : le noeud affiche si le robot est DANS ou HORS de la
# surface delimitee par la trajectoire (verifie : HORS, a 10 a 11 cm de la trajectoire, aux tailles 1 a 3).
if [[ " $CASES " == *" loin10_souffle "* || " $CASES " == *" souffle_libre "* ]]; then
  [[ "$DIST" =~ ^[0-9]+([.,][0-9]+)?$ ]] || { echo "souffle_libre / loin10_souffle : donner la distance buse-robot choisie a l'essai par paliers, en metres (ex. DIST=2.0)."; exit 2; }
  DIST=${DIST//,/.}
  if [ -s "$OUT/souffleur_distance.txt" ] && [ "$(cat "$OUT/souffleur_distance.txt")" != "$DIST" ]; then
    echo "$OUT contient deja des essais au souffleur a $(cat "$OUT/souffleur_distance.txt") m (ici : DIST=$DIST) : choisir un autre dossier, ou la meme distance."; exit 1
  fi
  if [ "$DRY" != "1" ]; then echo "$DIST" > "$OUT/souffleur_distance.txt"; fi
fi

NC=$(echo $CASES | wc -w); NK=$(echo $CONFIGS | wc -w)
TOTAL=$((N * NC * NK)); DONE=0; NFAIL=0
echo "campagne : $N blocs x $NC cas x $NK configs = $TOTAL essais, duree estimee ~$((TOTAL * DUREE_ESSAI / 60)) min (forme : $FORME x $TOURS ($DUR s), echelle $ECHELLE, gains $GAINS, dossier $OUT)"
echo "zone : $ZONE"
RUNNING=0                           # 1 pendant qu'un essai tourne : un essai interrompu ne doit pas compter comme fait
trap 'echo; touch "$OUT/.fin_essai" 2>/dev/null; if [ "$RUNNING" = "1" ] && [ -n "${f:-}" ] && [ -e "$f" ]; then mkdir -p "$OUT/incidents"; mv -f "$f" "$OUT/incidents/$(basename "$f" .csv)_interrompu_$(date +%H%M%S).csv"; echo "essai en cours interrompu : log range dans $OUT/incidents/ (il sera refait a la reprise)"; fi; echo "interrompu (les essais finis sont conserves : relancer la meme commande pour reprendre)"; exit 130' INT

# Liaison /odom : mesure de 6 s avant chaque essai (verif_lien.py ne commande rien). Si elle est insuffisante (robot trop loin du PC, Wi-Fi charge),
# on peut deplacer le robot ou le PC et mesurer a nouveau (Entree) : le robot peut ainsi etre eloigne ou rapproche a volonte, l'essai ne part que si la liaison est bonne.
# Mesure impossible (ROS absent, erreur) : on continue avec un avertissement ; le noeud garde de toute facon son arret de securite (/odom fige 1 s).
lien_ok() {
  [ "$LIEN" = "1" ] && [ "$DRY" != "1" ] && [ -f verif_lien.py ] || return 0
  local rc
  while true; do
    python3 verif_lien.py; rc=$?
    case $rc in
      0) return 0 ;;
      2) echo "   (verification de la liaison impossible : on continue ; le noeud arrete le robot si /odom se fige 1 s)"; return 0 ;;
      *) read -r -p "   Rapprocher le robot (ou le PC / le point d'acces), puis Entree pour mesurer a nouveau (Ctrl+C = arreter) " _ < "$TTY_DEV" || return 1 ;;
    esac
  done
}

# Cas souffle_rafales : le noeud ecrit ses messages dans $OUT/.dernier_noeud.log (pas a l'ecran). Cette fonction, lancee en
# arriere-plan pendant l'essai, recopie dans CE terminal chaque signal "SOUFFLER : rafale k" (avec un bip) ; elle s'arrete
# quand le fichier $OUT/.fin_essai apparait. Elle ne commande rien.
cue_watch() {
  local vu=0 n ligne pat="SOUFFLER"
  [ -n "${CUE_TYPE:-}" ] && pat="SOUFFLER|fin de la rafale"                 # fenetre libre (pied ou souffleur) : on signale aussi la FIN de la fenetre
  while [ ! -e "$OUT/.fin_essai" ]; do
    n=$(grep -cE "$pat" "$OUT/.dernier_noeud.log" 2>/dev/null); n=${n:-0}
    while [ "$vu" -lt "$n" ]; do
      vu=$((vu + 1))
      ligne=$(grep -E "$pat" "$OUT/.dernier_noeud.log" | sed -n "${vu}p" | sed 's/^.*SOUFFLER/SOUFFLER/')
      if [ "${CUE_TYPE:-}" = "pousse" ]; then
        case "$ligne" in
          SOUFFLER*) ligne="POUSSER : fenetre ouverte (${FEN_T0} a ${FEN_T1} s) : plusieurs poussees au pied, a des instants varies" ;;
          *)         ligne="STOP : fin des poussees" ;;
        esac
      elif [ "${CUE_TYPE:-}" = "souffle" ]; then
        case "$ligne" in
          SOUFFLER*) ligne="SOUFFLER LIBREMENT : fenetre ouverte (${FEN_T0} a ${FEN_T1} s) : rafales de 0,5 a 2 s, irregulieres, a des instants varies" ;;
          *)         ligne="STOP : fin du souffle" ;;
        esac
      fi
      printf '\a   >>> %s\n' "$ligne"
    done
    sleep 0.1
  done
}

for rep in $(seq 1 "$N"); do
  R=$(printf "%02d" "$rep")
  if [ "$ORDRE_FIXE" = "1" ]; then
    ITEMS=$(for c in $CASES; do for k in $CONFIGS; do echo "$c $k"; done; done)
  else
    ITEMS=$(for c in $CASES; do for k in $CONFIGS; do echo "$c $k"; done; done | shuf)
  fi
  echo "===== bloc $R / $N : ordre $(echo "$ITEMS" | tr ' ' ':' | tr '\n' ' ')"
  echo "$(date +%H:%M:%S) bloc $R : $(echo "$ITEMS" | tr '\n' ';')" >> "$OUT/ordre.txt"
  if [ "$PAUSE" = "1" ] && [ "$DRY" != "1" ]; then
    read -r -p "Verifier : zone libre ($ZONE), batterie > 11 V. Entree pour lancer le bloc " _
  fi
  while read -r c k; do
    [ -z "$c" ] && continue
    f="$OUT/${c}__${k}__${R}.csv"
    DONE=$((DONE + 1))
    if [ -s "$f" ] && [ "$(wc -l < "$f")" -gt "$MINL" ]; then echo "[$DONE/$TOTAL] $f deja fait"; continue; fi
    cmd="python3 tracking_node.py --ros-args $B $(case_args "$c") $(cfg_args "$k") -p log_path:=$f"
    [ "$VIZ" = "1" ] && cmd="$cmd -p viz:=true"
    echo "[$DONE/$TOTAL] $c / $k"
    if [ "$DRY" = "1" ]; then echo "   $cmd"; continue; fi
    case "$c" in
      loin10*)
        # le noeud ancre la trajectoire sur la pose du robot AU LANCEMENT : sans replacement, le depart derive d'un essai a l'autre (et sort de la zone libre)
        case "$c" in
          loin10_pousse)  if [ "$ECHELLE" = "1" ]; then NP_TXT="4 a 6 poussees du pied"; else NP_TXT="une poussee du pied toutes les 4 a 8 s environ"; fi
                          echo "   Poussees : a partir du signal POUSSER (12 s), $NP_TXT, a des instants varies (jamais deux a moins de 2 s), STOP a $T1_LOIN s ;"
                          echo "   meme personne, meme pied, force moderee, la meme a chaque essai ; compter les poussees. RESTER A PLUS DE 50 CM DU ROBOT ET NE PAS LE TOUCHER avant le signal (8 essais sur 15 ont eu un depart perturbe le 08/12)." ;;
          loin10_souffle) echo "   Souffleur a $DIST m (jet a ~10 cm du sol, vise le robot) : a partir du signal SOUFFLER LIBREMENT (12 s) jusqu'a STOP ($T1_LOIN s), des rafales de 0,5 a 2 s,"
                          echo "   irregulieres, a des instants varies (jamais deux a moins de 2 s), comme le vent ; compter les rafales. RESTER A PLUS DE 50 CM DU ROBOT avant le signal." ;;
        esac
        case "$c" in loin10_chocs) echo "   Chocs logiciels : rien a faire a la main (+1,0 rad/s, 1 s toutes les 4 s des 12 s) ; RESTER A PLUS DE 50 CM DU ROBOT et ne pas le toucher." ;; esac
        read -r -p "   Robot sur son repere de depart (cap vers l'avant de la trajectoire), immobile, personne ne le touche. Entree pour lancer (Ctrl+C = arreter) " _ < "$TTY_DEV" \
          || { echo "   CAMPAGNE ARRETEE : pas de clavier pour confirmer le replacement du robot."; exit 5; } ;;
    esac
    if [ "$c" = "souffle_libre" ]; then
      echo "   Souffleur a $DIST m (jet a ~10 cm du sol, vise le robot) : a partir du signal SOUFFLER LIBREMENT (5 s) jusqu'a STOP ($T1_LIBRE s), des rafales de 0,5 a 2 s,"
      echo "   irregulieres, a des instants varies (jamais deux a moins de 2 s), comme le vent ; compter les rafales. RESTER A PLUS DE 50 CM DU ROBOT avant le signal."
    fi
    if [ "$ENTREE" = "1" ]; then
      case "$c" in
        loin10*) ;;                                                                 # deja demande ci-dessus
        *) read -r -p "   Robot replace sur son repere, camera prete. Entree pour lancer l'essai (Ctrl+C = arreter) " _ < "$TTY_DEV" \
             || { echo "   CAMPAGNE ARRETEE : pas de clavier pour confirmer le lancement."; exit 5; } ;;
      esac
    fi
    lien_ok || { echo "   CAMPAGNE ARRETEE : liaison /odom insuffisante et pas de clavier pour recommencer la mesure."; exit 5; }
    RUNNING=1
    CW=""
    if [ "$c" = "souffle_rafales" ] || [ "$c" = "souffle_libre" ] || [ "$c" = "loin10_souffle" ] || [ "$c" = "loin10_pousse" ]; then
      rm -f "$OUT/.fin_essai"; : > "$OUT/.dernier_noeud.log"
      CUE_TYPE=""; FEN_T0=""; FEN_T1=""
      case "$c" in
        loin10_pousse)  CUE_TYPE=pousse; FEN_T0=12; FEN_T1=$T1_LOIN ;;
        loin10_souffle) CUE_TYPE=souffle; FEN_T0=12; FEN_T1=$T1_LOIN ;;
        souffle_libre)  CUE_TYPE=souffle; FEN_T0=5;  FEN_T1=$T1_LIBRE ;;
      esac
      cue_watch &                                                                   # signaux SOUFFLER / POUSSER affiches ici pendant l'essai
      CW=$!
    fi
    timeout -s INT -k 15 "$TMO" $cmd > "$OUT/.dernier_noeud.log" 2>&1 < /dev/null    # INT : le noeud envoie ses zeros avant de quitter
    rc=$?
    RUNNING=0
    if [ -n "$CW" ]; then touch "$OUT/.fin_essai"; wait "$CW" 2>/dev/null; fi
    if [ $rc -eq 3 ]; then
      # arret de securite du noeud : /odom s'est fige en cours d'essai (robot arrete par le noeud)
      mkdir -p "$OUT/incidents"; stamp=$(date +%d%m_%H%M%S)
      mv -f "$f" "$OUT/incidents/${c}__${k}__${R}_$stamp.csv" 2>/dev/null
      cp -f "$OUT/.dernier_noeud.log" "$OUT/incidents/${c}__${k}__${R}_$stamp.log" 2>/dev/null
      echo "   INCIDENT : /odom fige, robot arrete par le noeud (log dans $OUT/incidents/, essai non compte)"
      grep -h "ARRET DE SECURITE" "$OUT/.dernier_noeud.log" | tail -1
      echo "   CAMPAGNE ARRETEE : noter l'heure, la tension de batterie (ros2 topic echo --once /battery_state), verifier le bringup"
      echo "   (redemarrer le robot si besoin), puis relancer la MEME commande : les essais finis sont conserves."
      exit 3
    fi
    if [ $rc -ne 0 ] || [ "$(wc -l < "$f" 2>/dev/null || echo 0)" -le "$MINL" ]; then
      echo "   ECHEC (code $rc) : voir $OUT/.dernier_noeud.log ; essai non compte"; rm -f "$f"
      tail -3 "$OUT/.dernier_noeud.log"
      NFAIL=$((NFAIL + 1))
      if [ "$NFAIL" -ge 2 ]; then echo "   2 echecs de suite : campagne arretee, verifier le robot (bringup, /odom, batterie)."; exit 4; fi
      sleep "$GAP"; continue
    fi
    NFAIL=0
    # pose finale /odom (robot arrete) : sert a l'ecart de fermeture ; sans consequence si la commande echoue
    if command -v ros2 > /dev/null 2>&1; then
      fin=$(timeout 8 ros2 topic echo --once /odom --field pose.pose.position 2>/dev/null < /dev/null \
            | awk '/^x:/{x=$2} /^y:/{y=$2} END{if (x != "") print x "," y}')
      [ -n "$fin" ] && echo "$c,$k,$R,$fin" >> "$OUT/odom_final.csv"
    fi
    if [ "$c" = "loin10_pousse" ] || [ "$c" = "souffle_libre" ] || [ "$c" = "loin10_souffle" ]; then
      qui="poussees"; [ "$c" != "loin10_pousse" ] && qui="rafales"
      read -r -p "   Nombre de $qui donne(es) (vide = non note) : " np < "$TTY_DEV" || np=""
      if [[ "$np" =~ ^[0-9]+$ ]]; then
        [ -f "$OUT/poussees.csv" ] || echo "cas,config,rep,n_poussees" > "$OUT/poussees.csv"
        echo "$c,$k,$R,$np" >> "$OUT/poussees.csv"
      fi
    fi
    if [ "$SOL" = "1" ] && [ -r /dev/tty ] && [ -s "$f" ]; then
      # mesure au sol : ruban entre le repere de depart et la position d'arret du robot (moyenne des deux roues)
      read -r -p "   Ecart au sol pour $c / $k / bloc $R, en mm (vide = non mesure) : " ecart < /dev/tty
      ecart=${ecart//,/.}
      if [[ "$ecart" =~ ^[0-9]+(\.[0-9]+)?$ ]]; then
        [ -f "$OUT/ecarts_sol.csv" ] || echo "cas,config,rep,ecart_mm" > "$OUT/ecarts_sol.csv"
        echo "$c,$k,$R,$ecart" >> "$OUT/ecarts_sol.csv"
      elif [ -n "$ecart" ]; then
        echo "   valeur '$ecart' non numerique : ignoree"
      fi
      case "$c" in loin10*) ;; *) read -r -p "   Replacer le robot sur son repere de depart, puis Entree pour l'essai suivant " _ < /dev/tty ;; esac   # loin10* : invite avant chaque essai
    else
      sleep "$GAP"
    fi
  done <<< "$ITEMS"
done
echo "termine. Analyse :  python3 analyse_campagne.py $OUT --fig ../../docs/figures/fig_campagne"

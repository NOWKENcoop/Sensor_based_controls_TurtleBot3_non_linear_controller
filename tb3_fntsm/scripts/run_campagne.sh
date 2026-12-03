#!/usr/bin/env bash
# run_campagne.sh - campagne d'essais REPETES sur le robot, ordre aleatoire, reprise possible.
#
# A lancer depuis le dossier des scripts (celui de tracking_node.py), apres  source ~/projet_fntsm/env.sh
#   bash run_campagne.sh                       # campagne essentielle : 4 cas x 3 configs x 5 blocs = 60 essais (~1 h)
#   bash run_campagne.sh 3                     # 3 blocs seulement (36 essais, ~40 min)
#   CASES="gain_w biais_w" CONFIGS="sans fntsm fntsm_dob dob" ./run_campagne.sh 5 campagne_B
#   DRY=1 bash run_campagne.sh 1               # affiche les commandes sans lancer le robot
#   PAUSE=0 ./run_campagne.sh               # pas de pause entre les blocs
#   FORME=huit CASES="chocs_w nominal" ./run_campagne.sh 3 campagne_huit   # LE HUIT au lieu du cercle (2 huits, 62,8 s, zone libre 1,2 m x 1,2 m)
#                                           # un dossier ne melange pas les formes : il en garde la trace dans <dossier>/forme.txt
#   KY=100 KPHI=15 CASES="chocs_fort" ./run_campagne.sh 3 campagne_g100     # gains de la boucle EXTERNE (Kanayama) plus forts : le robot revient plus
#                                           # vite sur la trajectoire apres chaque choc (defaut : KY=30 KPHI=6, gains d'origine) ; un dossier = un jeu de gains
#                                           # (gains.txt) ; ne comparer les configurations (sans, fntsm, ...) qu'AVEC LES MEMES gains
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
#                                                                 toutes les 4 s (messages SOUFFLER, anneau orange dans RViz), n'applique rien)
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
FORME=${FORME:-cercle}              # cercle | huit
KY=${KY:-30.0}                      # gain ky de la boucle externe (Kanayama) : rattrapage de l'ecart lateral
KPHI=${KPHI:-6.0}                   # gain kphi : rattrapage de l'ecart de cap
for g in KY KPHI; do                # rclpy refuse un entier pour un parametre decimal : 100 -> 100.0
  v="${!g}"
  [[ "$v" =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "$g = '$v' : un nombre positif est attendu (ex. $g=100)"; exit 2; }
  [[ "$v" == *.* ]] || printf -v "$g" '%s.0' "$v"
done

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

if [ "$FORME" = "huit" ]; then
  # 2 huits exacts (62,8 s = 2 x 31,4 s) : le robot revient a son point de depart (anchor:=robot) ; a = 0,4 m, W = 0,2 rad/s (etape 7)
  B="-p traj:=eight -p anchor:=robot -p a:=0.4 -p W:=0.2 -p ky:=$KY -p kphi:=$KPHI -p rate:=20.0 -p duration:=62.8 -p quant_mode:=sd -p log_extra:=true"
  DUREE_ESSAI=78; ZONE="huit de 0,8 m + 0,5 m de marge (zone libre 1,2 m x 1,2 m)"
else
  # 3 tours exacts (47,1 s) : le robot revient a son point de depart (anchor:=robot), l'arene ne derive pas
  B="-p traj:=circle -p anchor:=robot -p radius:=0.3 -p v_ref:=0.12 -p ky:=$KY -p kphi:=$KPHI -p rate:=20.0 -p duration:=47.1 -p quant_mode:=sd -p log_extra:=true"
  DUREE_ESSAI=62; ZONE="cercle de 0,6 m + 0,5 m de marge"
fi
F="-p corr_tau:=0.2 -p dvd_tau:=0.3"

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

NC=$(echo $CASES | wc -w); NK=$(echo $CONFIGS | wc -w)
TOTAL=$((N * NC * NK)); DONE=0; NFAIL=0
echo "campagne : $N blocs x $NC cas x $NK configs = $TOTAL essais, duree estimee ~$((TOTAL * DUREE_ESSAI / 60)) min (forme : $FORME, gains $GAINS, dossier $OUT)"
RUNNING=0                           # 1 pendant qu'un essai tourne : un essai interrompu ne doit pas compter comme fait
trap 'echo; if [ "$RUNNING" = "1" ] && [ -n "${f:-}" ] && [ -e "$f" ]; then mkdir -p "$OUT/incidents"; mv -f "$f" "$OUT/incidents/$(basename "$f" .csv)_interrompu_$(date +%H%M%S).csv"; echo "essai en cours interrompu : log range dans $OUT/incidents/ (il sera refait a la reprise)"; fi; echo "interrompu (les essais finis sont conserves : relancer la meme commande pour reprendre)"; exit 130' INT

for rep in $(seq 1 "$N"); do
  R=$(printf "%02d" "$rep")
  ITEMS=$(for c in $CASES; do for k in $CONFIGS; do echo "$c $k"; done; done | shuf)
  echo "===== bloc $R / $N : ordre $(echo "$ITEMS" | tr ' ' ':' | tr '\n' ' ')"
  echo "$(date +%H:%M:%S) bloc $R : $(echo "$ITEMS" | tr '\n' ';')" >> "$OUT/ordre.txt"
  if [ "$PAUSE" = "1" ] && [ "$DRY" != "1" ]; then
    read -r -p "Verifier : zone libre ($ZONE), batterie > 11 V. Entree pour lancer le bloc " _
  fi
  while read -r c k; do
    [ -z "$c" ] && continue
    f="$OUT/${c}__${k}__${R}.csv"
    DONE=$((DONE + 1))
    if [ -s "$f" ] && [ "$(wc -l < "$f")" -gt 300 ]; then echo "[$DONE/$TOTAL] $f deja fait"; continue; fi
    cmd="python3 tracking_node.py --ros-args $B $(case_args "$c") $(cfg_args "$k") -p log_path:=$f"
    echo "[$DONE/$TOTAL] $c / $k"
    if [ "$DRY" = "1" ]; then echo "   $cmd"; continue; fi
    RUNNING=1
    timeout -s INT -k 15 150 $cmd > "$OUT/.dernier_noeud.log" 2>&1 < /dev/null    # INT : le noeud envoie ses zeros avant de quitter
    rc=$?
    RUNNING=0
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
    if [ $rc -ne 0 ] || [ "$(wc -l < "$f" 2>/dev/null || echo 0)" -le 300 ]; then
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
      read -r -p "   Replacer le robot sur son repere de depart, puis Entree pour l'essai suivant " _ < /dev/tty
    else
      sleep "$GAP"
    fi
  done <<< "$ITEMS"
done
echo "termine. Analyse :  python3 analyse_campagne.py $OUT --fig ../../docs/figures/fig_campagne"

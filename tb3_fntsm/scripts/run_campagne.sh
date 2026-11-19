#!/usr/bin/env bash
# run_campagne.sh - campagne d'essais REPETES sur le robot, ordre aleatoire, reprise possible.
#
# A lancer depuis le dossier des scripts (celui de tracking_node.py), apres  source ~/projet_fntsm/env.sh
#   bash run_campagne.sh                       # campagne essentielle : 4 cas x 3 configs x 5 blocs = 60 essais (~1 h)
#   bash run_campagne.sh 3                     # 3 blocs seulement (36 essais, ~40 min)
#   CASES="gain_w biais_w" CONFIGS="sans fntsm fntsm_dob dob" ./run_campagne.sh 5 campagne_B
#   DRY=1 bash run_campagne.sh 1               # affiche les commandes sans lancer le robot
#   PAUSE=0 ./run_campagne.sh               # pas de pause entre les blocs
#   SOL=1 CASES="tapis" ./run_campagne.sh 3 campagne_tapis   # etape 10 : apres CHAQUE essai, le script demande
#                                           # l'ecart mesure au sol (mm), l'ecrit dans ecarts_sol.csv, puis attend
#                                           # que le robot soit replace sur son repere de depart
#
# Cas      : nominal | biais_w | gain_w | gain_v | choc_w        (perturbations injectees par logiciel)
#            choc_w02                                            (choc de 0,2 s, duree de l'article)
#            charge | tapis | seuil | souffle | poussee          (perturbations PHYSIQUES, etape 10 : mettre en place
#            la perturbation AVANT de lancer, un seul cas physique par lancement :  CASES="tapis" ./run_campagne.sh 3 camp_tapis)
# Configs  : sans | ff | fntsm | dob | fntsm_dob   (inner_loop du noeud ; sans = aucune boucle interne)
# Un BLOC = un essai de chaque (cas, config), dans un ordre melange (limite l'effet de la derive : batterie,
# sol, temperature). L'analyse compare les configurations d'un meme bloc par paires.
# Fichiers : <dossier>/<cas>__<config>__<bloc>.csv ; un essai deja fait n'est pas refait (relancer = reprendre).
# Arret : Ctrl+C -> le noeud envoie une vitesse nulle puis le script s'arrete.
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

if [ "$DRY" != "1" ]; then
  if [ "${ROS_DOMAIN_ID:-}" != "47" ]; then
    echo "ROS_DOMAIN_ID = '${ROS_DOMAIN_ID:-}' : faire  source ~/projet_fntsm/env.sh  dans ce terminal (domaine 47)."; exit 1
  fi
  [ -f tracking_node.py ] || { echo "tracking_node.py introuvable : se placer dans le dossier des scripts."; exit 1; }
fi
mkdir -p "$OUT"

# 3 tours exacts (47,1 s) : le robot revient a son point de depart (anchor:=robot), l'arene ne derive pas
B="-p traj:=circle -p anchor:=robot -p radius:=0.3 -p v_ref:=0.12 -p ky:=30.0 -p kphi:=6.0 -p rate:=20.0 -p duration:=47.1 -p quant_mode:=sd -p log_extra:=true"
F="-p corr_tau:=0.2 -p dvd_tau:=0.3"

case_args() {
  case "$1" in
    nominal|charge|tapis|seuil|souffle|poussee) echo "" ;;
    biais_w) echo "-p pert_w_bias:=0.06 -p pert_t0:=10.0 -p pert_t1:=25.0" ;;
    gain_w)  echo "-p pert_w_gain:=0.8 -p pert_t0:=10.0 -p pert_t1:=1000.0" ;;
    gain_v)  echo "-p pert_v_gain:=0.8 -p pert_t0:=10.0 -p pert_t1:=1000.0" ;;
    choc_w)  echo "-p pert_w_bias:=0.3 -p pert_t0:=15.0 -p pert_t1:=15.6" ;;
    choc_w02) echo "-p pert_w_bias:=0.3 -p pert_t0:=15.0 -p pert_t1:=15.2" ;;     # choc de 0,2 s = duree de l'article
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
echo "campagne : $N blocs x $NC cas x $NK configs = $TOTAL essais, duree estimee ~$((TOTAL * 62 / 60)) min (dossier $OUT)"
trap 'echo; echo "interrompu (les essais finis sont conserves : relancer la meme commande pour reprendre)"; exit 130' INT

for rep in $(seq 1 "$N"); do
  R=$(printf "%02d" "$rep")
  ITEMS=$(for c in $CASES; do for k in $CONFIGS; do echo "$c $k"; done; done | shuf)
  echo "===== bloc $R / $N : ordre $(echo "$ITEMS" | tr ' ' ':' | tr '\n' ' ')"
  echo "$(date +%H:%M:%S) bloc $R : $(echo "$ITEMS" | tr '\n' ';')" >> "$OUT/ordre.txt"
  if [ "$PAUSE" = "1" ] && [ "$DRY" != "1" ]; then
    read -r -p "Verifier : zone libre (cercle de 0,6 m + 0,5 m de marge), batterie > 11 V. Entree pour lancer le bloc " _
  fi
  while read -r c k; do
    [ -z "$c" ] && continue
    f="$OUT/${c}__${k}__${R}.csv"
    DONE=$((DONE + 1))
    if [ -s "$f" ] && [ "$(wc -l < "$f")" -gt 300 ]; then echo "[$DONE/$TOTAL] $f deja fait"; continue; fi
    cmd="python3 tracking_node.py --ros-args $B $(case_args "$c") $(cfg_args "$k") -p log_path:=$f"
    echo "[$DONE/$TOTAL] $c / $k"
    if [ "$DRY" = "1" ]; then echo "   $cmd"; continue; fi
    timeout -s INT -k 15 150 $cmd > "$OUT/.dernier_noeud.log" 2>&1 < /dev/null    # INT : le noeud envoie ses zeros avant de quitter
    rc=$?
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
      continue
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

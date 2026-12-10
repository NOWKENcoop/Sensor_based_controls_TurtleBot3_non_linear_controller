# raccourcis.sh : à charger (source) dans CHAQUE terminal, dans ~/projet_fntsm/src/tb3_fntsm/scripts
#   source ~/projet_fntsm/env.sh
#   source raccourcis.sh
# Ne fait que définir des variables et une fonction (rien n'est lancé, aucun fichier hors du dossier n'est touché).
# Les raccourcis ne sont PAS dans env.sh : un terminal où ils manquent lance le nœud sur le parcours par défaut.

CERCLE2="-p traj:=circle -p anchor:=robot -p radius:=0.3 -p v_ref:=0.12 -p ky:=100.0 -p kphi:=15.0 -p rate:=20.0 -p duration:=47.1 -p quant_mode:=sd -p log_extra:=true"
HUIT2="-p traj:=eight -p anchor:=robot -p a:=0.4 -p W:=0.2 -p ky:=100.0 -p kphi:=15.0 -p rate:=20.0 -p duration:=62.8 -p quant_mode:=sd -p log_extra:=true"
SANS="-p inner_loop:=none"
FNTSM="-p inner_loop:=fntsm -p corr_tau:=0.2 -p dvd_tau:=0.3"                            # FNTSM sans observateur (comme run_campagne.sh)
AVEC="-p inner_loop:=fntsm_dob -p corr_tau:=0.2 -p dvd_tau:=0.3 -p dob_tau:=0.3"          # FNTSM + observateur
FORT="-p pert_w_bias:=1.0 -p pert_t0:=5.0 -p pert_t1:=1000.0 -p pert_period:=4.0 -p pert_on:=1.0"   # chocs_fort : +1,0 rad/s, 1 s toutes les 4 s
BLANC="-p pert_cue:=true -p pert_t0:=5.0 -p pert_t1:=1000.0 -p pert_period:=4.0 -p pert_on:=1.0"    # signal seulement, RIEN n'est appliqué (souffleur)
VIZ="-p viz:=true -p wait_go:=true"                                                      # RViz + départ à la touche Entrée
# DÉPART DÉCALÉ (avec HUIT2/CERCLE2, anchor:=robot) : le DÉBUT de la trajectoire est décalé par rapport au robot, qui doit la rejoindre.
# Pas de phase d'approche (le nœud passe en mode article). NE PLUS TOUCHER LE ROBOT après le lancement du nœud (le nœud le signale s'il a bougé).
# Depuis le 10/12 (remarque de l'encadrant) le robot démarre TOUJOURS éloigné (LOIN10), au cercle comme au huit, et la trajectoire est agrandie
# (ECHELLE=2 dans run_campagne.sh, --echelle 2 dans rviz_suivi.py). Les raccourcis ci-dessous restent à la taille d'origine.
# HUIT, robot ÉLOIGNÉ et HORS de la surface du huit (derrière à droite du point de croisement ; la trajectoire démarre devant-gauche du robot) :
LOIN10="-p start_dx:=0.10 -p start_dy:=0.10"                                             # ~10 cm de la trajectoire (vérifié : HORS de la surface)
LOIN18="-p start_dx:=0.18 -p start_dy:=0.18"                                             # ~18 cm
LOIN25="-p start_dx:=0.25 -p start_dy:=0.25"                                             # ~26 cm (le plus loin proposé)
# Petits décalages (utiles au CERCLE ; au HUIT le robot se retrouve SUR l'autre branche de la trajectoire, donc pas éloigné : le nœud le signale) :
DEC3="-p start_dy:=0.03"                                                                 # trajectoire 3 cm à GAUCHE du robot
DEC5="-p start_dy:=0.05"                                                                 # trajectoire 5 cm à GAUCHE du robot
DEC5CAP="-p start_dy:=0.05 -p start_dphi_deg:=15.0"                                      # 5 cm à gauche ET cap décalé de 15° (rotation ~1 rad/s)

# controle : à lancer AVANT chaque essai. Vérifie le domaine, les raccourcis, et qu'aucun nœud de suivi ne traîne.
controle() {
  local ok=1
  if [ "${ROS_DOMAIN_ID:-}" != "47" ]; then echo "!! ROS_DOMAIN_ID = '${ROS_DOMAIN_ID:-}' (attendu 47) : faire  source ~/projet_fntsm/env.sh"; ok=0; fi
  for v in CERCLE2 HUIT2 SANS FNTSM AVEC FORT BLANC VIZ LOIN10 LOIN18 LOIN25 DEC3 DEC5 DEC5CAP; do
    if [ -z "${!v}" ]; then echo "!! \$$v est vide : faire  source raccourcis.sh"; ok=0; fi
  done
  if [ -f tracking_node.py ] && ! grep -q "start_dx" tracking_node.py; then
    echo "!! tracking_node.py est l'ANCIENNE version (sans depart decale) : copier la nouvelle dans ce dossier (ROS ignore sans rien dire un -p qu'il ne connait pas)"; ok=0
  fi
  if [ -f run_campagne.sh ] && ! grep -q "loin10_pousse" run_campagne.sh; then
    echo "!! run_campagne.sh est l'ANCIENNE version (sans les cas loin10 / loin10_pousse / loin10_souffle) : copier la nouvelle dans ce dossier"; ok=0
  fi
  if [ -f run_campagne.sh ] && ! grep -q "ECHELLE" run_campagne.sh; then
    echo "!! run_campagne.sh est l'ANCIENNE version (sans ECHELLE ni loin10_chocs) : copier la nouvelle dans ce dossier"; ok=0
  fi
  if [ -f rviz_suivi.py ] && ! grep -q "\-\-echelle" rviz_suivi.py; then
    echo "!! rviz_suivi.py est l'ANCIENNE version (sans --echelle) : copier la nouvelle dans ce dossier"; ok=0
  fi
  if [ -f analyse_depart.py ] && ! grep -q "dossier" analyse_depart.py; then
    echo "!! analyse_depart.py est l'ANCIENNE version (sans --dossier) : copier la nouvelle dans ce dossier"; ok=0
  fi
  if [ ! -f obs_hl.py ]; then
    echo "!! obs_hl.py est absent de ce dossier (estimateur de perturbation hors ligne) : le copier ici"; ok=0
  fi
  if command -v ros2 >/dev/null 2>&1; then
    local n; n=$(ros2 node list 2>/dev/null | grep -c "tracking_node")
    if [ "$n" != "0" ]; then echo "!! un tracking_node tourne deja ($n) : pkill -INT -f tracking_node.py  (puis relancer controle)"; ok=0; fi
    local p; p=$(ros2 topic info /cmd_vel 2>/dev/null | awk '/Publisher count/ {print $3}')
    if [ -n "$p" ] && [ "$p" != "0" ]; then echo "!! /cmd_vel a $p publieur(s) : attendu 0 avant un essai"; ok=0; fi
  else
    echo "?? ros2 introuvable dans ce terminal : verification des noeuds impossible"; ok=0
  fi
  if [ "$ok" = "1" ]; then echo "controle OK : domaine 47, raccourcis definis, aucun tracking_node, /cmd_vel sans publieur"; return 0; fi
  return 1
}
echo "raccourcis charges (CERCLE2 HUIT2 SANS FNTSM AVEC FORT BLANC VIZ LOIN10 LOIN18 LOIN25 DEC3 DEC5 DEC5CAP). Lancer  controle  avant chaque essai."

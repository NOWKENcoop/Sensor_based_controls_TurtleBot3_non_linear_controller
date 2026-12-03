#!/usr/bin/env bash
# lancer_gazebo.sh - ouvre Gazebo avec la scene du suivi : sol quadrille, arene, camera, physique a 1 kHz (temps reel).
# Le monde est VIDE : gazebo_viz.py y dessine le parcours, y pose le TurtleBot3 simule (plugin diff_drive, espace de noms /sim,
# topics /sim/cmd_vel et /sim/odom) et y recopie le robot reel. Rien de ce qui est dans Gazebo ne lit ni n'ecrit /cmd_vel
# ni /odom (ceux du vrai robot).
#
# A lancer depuis le dossier des scripts, apres  source ~/projet_fntsm/env.sh
#   bash lancer_gazebo.sh                         # arene de 1,6 m (cercle R = 0,3 m), vue inclinee
#   ARENE=2.4 bash lancer_gazebo.sh               # arene plus grande (huit)
#   VUE=haut bash lancer_gazebo.sh                # camera au-dessus de la scene (comme la carte de live_view.py)
#   bash lancer_gazebo.sh verif                   # verifie seulement le monde (gz sdf -k) et le plugin, puis quitte
# Puis, dans un AUTRE terminal (apres source env.sh) :  python3 gazebo_viz.py --reel --sim     (voir le README)
# Fermer Gazebo : Ctrl+C dans ce terminal. En cas de blocage :  pkill -f gzserver ; pkill -f gzclient
set -u
cd "$(dirname "$0")" || exit 1
ARENE=${ARENE:-1.6}
VUE=${VUE:-incline}
if [ "${ROS_DOMAIN_ID:-}" != "47" ]; then
  echo "ROS_DOMAIN_ID = '${ROS_DOMAIN_ID:-}' : faire  source ~/projet_fntsm/env.sh  dans ce terminal (domaine 47, celui de gazebo_viz.py)."; exit 1
fi
command -v gzserver > /dev/null || { echo "gzserver introuvable : Gazebo n'est pas installe."; exit 1; }
python3 gazebo_viz.py --ecrire-monde monde_suivi.world --arene "$ARENE" --vue "$VUE" || exit 1
if command -v gz > /dev/null; then
  if gz sdf -k monde_suivi.world > /tmp/gz_verif.txt 2>&1; then
    echo "monde_suivi.world valide (gz sdf -k)"
  else
    echo "monde_suivi.world INVALIDE selon gz sdf -k :"; cat /tmp/gz_verif.txt; exit 1
  fi
else
  echo "(commande gz absente : verification du monde sautee)"
fi
# plugin de conduite du robot simule (paquet ros-humble-gazebo-plugins)
LIB=""
for d in ${AMENT_PREFIX_PATH//:/ }; do
  if [ -f "$d/lib/libgazebo_ros_diff_drive.so" ]; then LIB="$d/lib/libgazebo_ros_diff_drive.so"; break; fi
done
if [ -n "$LIB" ]; then
  echo "plugin diff_drive trouve : $LIB"
else
  echo "ATTENTION : libgazebo_ros_diff_drive.so introuvable (sudo apt install ros-humble-gazebo-plugins)."
  echo "            Sans lui le robot Gazebo ne peut pas rouler : gazebo_viz.py --sim s'arretera sur 'pas de /sim/odom'."
fi
[ "${1:-}" = "verif" ] && exit 0
echo "Ouverture de Gazebo (la premiere fois, quelques dizaines de secondes)."
echo "Barre du bas de Gazebo : 'Real Time Factor' doit rester proche de 1.00 (sinon le robot simule est ralenti)."
echo "Ensuite, dans un autre terminal :  python3 gazebo_viz.py --reel --sim"
exec ros2 launch gazebo_ros gazebo.launch.py world:="$PWD/monde_suivi.world" verbose:=true

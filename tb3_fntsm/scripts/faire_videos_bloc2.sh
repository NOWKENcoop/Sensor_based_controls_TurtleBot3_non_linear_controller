#!/bin/bash
# faire_videos_bloc2.sh - TOUT LE TRAITEMENT DES VIDEOS DU BLOC 2, DANS LE BON ORDRE, en une seule commande.
#   1. attend la fin d'une conversion ffmpeg encore en cours, puis (re)convertit les films d'ecran .webm en .mp4 s'ils sont absents ou invalides
#   2. decoupe un clip par essai (telephone, puis RViz) : un plan est affiche et garde dans /tmp/decoupe_*.txt
#   3. copie les clips *_02.mp4 dans le depot (docs/videos et docs/videos/rviz)
#   4. fabrique les GIF
#   5. remplit les tableaux de la section 8 du README (tableau_clips.py)
# Rien n'est supprime, sauf un fichier temporaire .part laisse par une conversion interrompue. Relancer le script est sans risque :
# les etapes deja faites sont ignorees.
#
# Usage :  bash ~/projet_fntsm/src/tb3_fntsm/scripts/faire_videos_bloc2.sh
# Variables facultatives : V (dossier des films), TEL et RV (dossiers de sortie), SRC (depot), SC (dossier des scripts)
set -u
V=${V:-$HOME/Videos/Screencasts/new_loin10}
TEL=${TEL:-$HOME/Videos/Screencasts/essais_tel_v2}
RV=${RV:-$HOME/Videos/Screencasts/essais_rviz_v2b}
SRC=${SRC:-$HOME/projet_fntsm/src}
SC=${SC:-$SRC/tb3_fntsm/scripts}

FF=$(command -v ffmpeg || python3 -c "import imageio_ffmpeg;print(imageio_ffmpeg.get_ffmpeg_exe())" 2>/dev/null)
[ -n "$FF" ] || { echo "ffmpeg introuvable : pip install --user imageio-ffmpeg"; exit 1; }
[ -d "$V" ] || { echo "dossier des films introuvable : $V"; exit 1; }
cd "$SC" || { echo "dossier des scripts introuvable : $SC"; exit 1; }
for f in decouper_videos.py clips_to_gifs.py tableau_clips.py; do [ -f "$f" ] || { echo "$f manque dans $SC"; exit 1; }; done
grep -q "nostdin" decouper_videos.py || { echo "decouper_videos.py est l'ancienne version : recopier celle de ~/Téléchargements"; exit 1; }

echo "=== 1/5  films d'ecran : conversion .webm -> .mp4 ==="
n=0
while pgrep -x ffmpeg >/dev/null 2>&1; do
  n=$((n + 1)); [ $n -gt 180 ] && { echo "un ffmpeg tourne encore apres 15 min : arret"; exit 1; }
  [ $((n % 6)) -eq 1 ] && echo "   une conversion tourne dans un autre terminal, j'attends..."
  sleep 5
done
valide() { "$FF" -v error -i "$1" -t 2 -f null - >/dev/null 2>&1; }
ECHEC=0; FAITS=0
for f in "$V"/{cercle,huit}/screen_rviz/*.webm; do
  [ -f "$f" ] || continue
  m="${f%.webm}.mp4"
  if valide "$m"; then continue; fi
  echo "   conversion : $(basename "$f")"
  rm -f "$m.part"
  if "$FF" -nostdin -y -loglevel error -i "$f" -vf "scale=trunc(iw/2)*2:trunc(ih/2)*2" -c:v libx264 -crf 23 -preset veryfast -pix_fmt yuv420p -an -f mp4 "$m.part"; then
    mv -f "$m.part" "$m"; touch -r "$f" "$m"; FAITS=$((FAITS + 1))
  else
    rm -f "$m.part"; echo "   ECHEC : $f"; ECHEC=1
  fi
done
[ $ECHEC -eq 0 ] || { echo "des conversions ont echoue : le message d'ffmpeg est ci-dessus, le coller dans le chat"; exit 1; }
echo "   $FAITS conversion(s) faite(s) ; tous les .mp4 d'ecran sont valides"

echo "=== 2/5  decoupe des clips ==="
python3 decouper_videos.py --films "$V/cercle/tel_video"   --dossiers v2_cercle --sortie "$TEL" 2>&1 | tee /tmp/decoupe_tel_cercle.txt  | grep -E "films,|_02|essais dans un film" 
python3 decouper_videos.py --films "$V/huit/tel_tel"       --dossiers v2_huit   --sortie "$TEL" 2>&1 | tee /tmp/decoupe_tel_huit.txt    | grep -E "films,|_02|essais dans un film"
python3 decouper_videos.py --films "$V/cercle/screen_rviz" --dossiers v2_cercle --sortie "$RV" --fps 15 --crf 28 2>&1 | tee /tmp/decoupe_rviz_cercle.txt | grep -E "films,|_02|essais dans un film"
python3 decouper_videos.py --films "$V/huit/screen_rviz"   --dossiers v2_huit   --sortie "$RV" --fps 15 --crf 28 2>&1 | tee /tmp/decoupe_rviz_huit.txt   | grep -E "films,|_02|essais dans un film"

echo "=== 3/5  copie dans le depot ==="
cd "$SRC" || { echo "depot introuvable : $SRC"; exit 1; }
mkdir -p docs/videos/rviz docs/gifs
N1=$(ls "$TEL"/*_02.mp4 2>/dev/null | wc -l); N2=$(ls "$RV"/*_02.mp4 2>/dev/null | wc -l)
echo "   clips telephone du bloc 2 : $N1 sur 24 ; clips RViz du bloc 2 : $N2 sur 24"
[ "$N2" -gt 0 ] || { echo "aucun clip RViz produit : voir les plans ci-dessus (/tmp/decoupe_rviz_*.txt)"; exit 1; }
[ "$N1" -gt 0 ] && cp "$TEL"/*_02.mp4 docs/videos/
cp "$RV"/*_02.mp4 docs/videos/rviz/

echo "=== 4/5  GIF ==="
python3 tb3_fntsm/scripts/clips_to_gifs.py --largeur 320 --fps 5 --couleurs 64 --essais \
  cercle_x2_loin10_sans_02 cercle_x2_loin10_fntsm_dob_02 cercle_x2_loin10_chocs_sans_02 cercle_x2_loin10_chocs_fntsm_dob_02 \
  huit_x2_loin10_sans_02 huit_x2_loin10_fntsm_dob_02 huit_x2_loin10_chocs_sans_02 huit_x2_loin10_chocs_fntsm_dob_02 \
  huit_x2_loin10_pousse_sans_02 huit_x2_loin10_pousse_fntsm_dob_02

echo "=== 5/5  tableaux du README ==="
python3 tb3_fntsm/scripts/tableau_clips.py --readme README.md --bloc 2 | tail -25

echo
du -sh docs/gifs docs/videos
echo
echo "=== A ENVOYER DANS LE CHAT : les lignes des plans qui parlent d'un essai incomplet ou sans film ==="
grep -h "_02" /tmp/decoupe_tel_cercle.txt /tmp/decoupe_tel_huit.txt /tmp/decoupe_rviz_cercle.txt /tmp/decoupe_rviz_huit.txt | grep -E "AUCUN|INCOMPLET|manque" || echo "(aucun)"

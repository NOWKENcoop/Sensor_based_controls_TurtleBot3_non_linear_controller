#!/usr/bin/env python3
"""
Genere un modele SDF "visuel seulement" (pas de collision, statique) qui dessine dans Gazebo
la trajectoire de reference de tracking_node : trait vert, disque orange au point de depart,
trait jaune dans la direction du cap de depart.

    python3 make_ref_sdf.py --x0 0.3 --y0 0.0 --phi0_deg 90 --radius 0.5 --out ref_traj.sdf

Les parametres x0, y0, phi0_deg, radius, v_ref... sont ceux donnes a tracking_node.
Ils sont exprimes dans le repere odom ; si le robot ne demarre pas a l'origine du monde Gazebo,
donner sa pose de depart avec --world-x --world-y --world-yaw-deg.
"""
import argparse, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tracking_core import Circle, Eight

ap = argparse.ArgumentParser()
ap.add_argument("--traj", choices=["circle", "eight"], default="circle")
ap.add_argument("--x0", type=float, default=0.3)
ap.add_argument("--y0", type=float, default=0.0)
ap.add_argument("--phi0_deg", type=float, default=90.0)
ap.add_argument("--radius", type=float, default=0.5)
ap.add_argument("--v_ref", type=float, default=0.15)
ap.add_argument("--a", type=float, default=0.7)
ap.add_argument("--W", type=float, default=0.2)
ap.add_argument("--world-x", type=float, default=0.0)
ap.add_argument("--world-y", type=float, default=0.0)
ap.add_argument("--world-yaw-deg", type=float, default=0.0)
ap.add_argument("--segments", type=int, default=0)
ap.add_argument("--name", default="ref_traj")
ap.add_argument("--out", default="ref_traj.sdf")
a = ap.parse_args()

ph0 = math.radians(a.phi0_deg)
if a.traj == "circle":
    tr = Circle(a.x0, a.y0, ph0, a.radius, a.v_ref)
    period, n = 2 * math.pi / abs(tr.w0), a.segments or 120
else:
    tr = Eight(a.x0, a.y0, ph0, a.a, a.W)
    period, n = 2 * math.pi / a.W, a.segments or 240

pts = [tr.ref(period * k / n)[:2] for k in range(n + 1)]
Z, TH = 0.004, 0.004           # hauteur du centre et epaisseur (m) : le robot roule dessus sans le voir

def visual(name, x, y, ang, sx, sy, rgb, shape="box", r=0.0):
    col = f"{rgb[0]} {rgb[1]} {rgb[2]} 1"
    if shape == "box":
        geom = f"<box><size>{sx:.4f} {sy:.4f} {TH}</size></box>"
    else:
        geom = f"<cylinder><radius>{r}</radius><length>{TH * 1.5}</length></cylinder>"
    return (f'    <visual name="{name}"><cast_shadows>false</cast_shadows>'
            f'<pose>{x:.4f} {y:.4f} {Z + 0.001} 0 0 {ang:.5f}</pose><geometry>{geom}</geometry>'
            f'<material><ambient>{col}</ambient><diffuse>{col}</diffuse><emissive>{col}</emissive></material></visual>')

vis = []
for k in range(n):
    (x1, y1), (x2, y2) = pts[k], pts[k + 1]
    L = math.hypot(x2 - x1, y2 - y1)
    vis.append(visual(f"seg{k:03d}", (x1 + x2) / 2, (y1 + y2) / 2, math.atan2(y2 - y1, x2 - x1),
                      L * 1.08 + 0.002, 0.02, (0.0, 0.8, 0.1)))
vis.append(visual("start", a.x0, a.y0, 0, 0, 0, (1.0, 0.5, 0.0), "cyl", 0.04))
d = 0.10
vis.append(visual("heading", a.x0 + d / 2 * math.cos(ph0), a.y0 + d / 2 * math.sin(ph0), ph0, d, 0.02, (1.0, 0.9, 0.0)))

sdf = f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{a.name}">
    <static>true</static>
    <pose>{a.world_x} {a.world_y} 0 0 0 {math.radians(a.world_yaw_deg):.5f}</pose>
    <link name="link">
{chr(10).join(vis)}
    </link>
  </model>
</sdf>
"""
open(a.out, "w").write(sdf)
print(f"{a.out} ecrit : {len(vis)} elements visuels, trajectoire '{a.traj}' (periode {period:.1f} s)")
if a.traj == "circle":
    print(f"cercle de centre ({tr.cx:.2f}, {tr.cy:.2f}) m, rayon {a.radius} m, "
          f"depart ({a.x0}, {a.y0}) cap {a.phi0_deg} deg, sens {'anti-horaire' if tr.sg > 0 else 'horaire'}")
print("\nCommande de chargement dans Gazebo (Humble / Gazebo Classic), Gazebo deja lance :")
print(f"  ros2 run gazebo_ros spawn_entity.py -entity {a.name} -file {a.out}")
print("Pour l'enlever :")
print(f"  ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity \"{{name: '{a.name}'}}\"")

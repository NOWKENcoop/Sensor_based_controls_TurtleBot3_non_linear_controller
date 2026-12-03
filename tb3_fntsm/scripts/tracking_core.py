"""
tracking_core.py - coeur de la commande de suivi (Python pur, SANS ROS).

Utilise a la fois par le noeud ROS 2 (tracking_node.py) et par la simulation
hors-ROS (engage_sim.py), pour que ce qui est teste ici soit ce qui tourne dans Gazebo.

Modes :
  'article' : Kanayama de l'article, horloge de reference = temps (comportement de base)
  'hybrid'  : phase d'approche (tourner - avancer - se mettre dans l'axe), puis Kanayama
              avec une horloge de reference qui demarre a l'engagement   <- recommande
La boucle interne robuste (FNTSM adaptee) est dans inner_loop.py ; ce module fournit aussi la
quantification de la commande (CmdQuantizer) et les perturbations d'essai (Perturbation).

Saturation : en plus des bornes vmax / wmax, la commande est saturee AU NIVEAU DES
ROUES (|v| + |w| L/2 <= v_roue_max) en reduisant v et w du meme facteur, ce qui
conserve la courbure w/v. Constat sur le Burger reel : sans cela, v = 0.22 et
w = 1.15 demandent ~0.31 m/s a la roue exterieure, le pilote l'ecrete, le robot
tourne trop peu et l'erreur diverge.
"""
import math


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clip(x, lo, hi):
    return max(lo, min(hi, x))


# ----------------------------------------------------------------------------
# Trajectoires : ref(s) -> (xr, yr, phir, vr, wr), s = "temps de reference"
# Ancrees sur une pose de depart (x0, y0, phi0) exprimee dans le repere odom.
# ----------------------------------------------------------------------------
class Circle:
    def __init__(self, x0, y0, phi0, R=0.5, v_ref=0.15, ccw=True):
        self.sg = 1.0 if ccw else -1.0
        self.R, self.v_ref = R, v_ref
        self.w0 = self.sg * v_ref / R
        # centre a gauche (ccw) ou a droite (cw) du cap de depart
        self.cx = x0 - self.sg * R * math.sin(phi0)
        self.cy = y0 + self.sg * R * math.cos(phi0)
        self.a0 = math.atan2(y0 - self.cy, x0 - self.cx)
        self.start = (x0, y0, phi0)

    def ref(self, s):
        a = self.a0 + self.w0 * s
        return (self.cx + self.R * math.cos(a), self.cy + self.R * math.sin(a),
                wrap(a + self.sg * math.pi / 2), self.v_ref, self.w0)


class Eight:
    """Huit (Gerono) : x = a sin(W s), y = a sin(W s) cos(W s), tourne pour partir au cap phi0."""
    def __init__(self, x0, y0, phi0, a=0.7, W=0.2):
        self.a, self.W = a, W
        self.rot = phi0 - math.pi / 4          # le huit part a 45 deg dans son repere
        self.x0, self.y0 = x0, y0
        self.start = (x0, y0, phi0)

    def ref(self, s):
        a, W = self.a, self.W
        c1, s1, c2, s2 = math.cos(W * s), math.sin(W * s), math.cos(2 * W * s), math.sin(2 * W * s)
        x, y = a * s1, 0.5 * a * s2
        dx, dy = a * W * c1, a * W * c2
        ddx, ddy = -a * W * W * s1, -2 * a * W * W * s2
        vr = math.hypot(dx, dy)
        wr = (dx * ddy - ddx * dy) / (dx * dx + dy * dy)
        cr, sr = math.cos(self.rot), math.sin(self.rot)
        return (self.x0 + cr * x - sr * y, self.y0 + sr * x + cr * y,
                wrap(math.atan2(dy, dx) + self.rot), vr, wr)


# ----------------------------------------------------------------------------
class Tracker:
    def __init__(self, traj, mode="hybrid", kx=1.7, ky=1.7, kphi=1.5,
                 vmax=0.22, wmax=2.84,
                 # saturation roues (Burger : ecartement 0.160 m, ~0.22 m/s par roue)
                 v_roue_max=0.20, L=0.160,
                 # approche
                 k_rho=0.8, k_alpha=2.0, w_min=0.15, rho_stop=0.03, phi_tol=0.05,
                 alpha_go=0.15, alpha_back=0.6, v_min=0.03):
        self.traj, self.mode = traj, mode
        self.kx, self.ky, self.kphi = kx, ky, kphi
        self.vmax, self.wmax = vmax, wmax
        self.v_roue_max, self.L = v_roue_max, L
        self.k_rho, self.k_alpha, self.w_min = k_rho, k_alpha, w_min
        self.rho_stop, self.phi_tol = rho_stop, phi_tol
        self.alpha_go, self.alpha_back, self.v_min = alpha_go, alpha_back, v_min
        self.reset()

    def reset(self):
        self.s = 0.0
        self.state = "TRACK" if self.mode == "article" else "ALIGN"
        self.t_engage = None
        self.t = 0.0

    # --- Kanayama (eq. 49 et 53 de l'article) ---------------------------------
    def kanayama(self, pose, ref):
        x, y, phi = pose
        xr, yr, phir, vr, wr = ref
        dx, dy = xr - x, yr - y
        xe = math.cos(phi) * dx + math.sin(phi) * dy
        ye = -math.sin(phi) * dx + math.cos(phi) * dy
        phie = wrap(phir - phi)
        vd = self.kx * xe + vr * math.cos(phie)
        wd = wr + vr * (self.ky * ye + self.kphi * math.sin(phie))
        return vd, wd, (xe, ye, phie)

    def _sat(self, v, w):
        """Bornes v/w, puis saturation des roues a courbure w/v constante."""
        v, w = clip(v, -self.vmax, self.vmax), clip(w, -self.wmax, self.wmax)
        if self.v_roue_max and self.v_roue_max > 0:
            m = abs(v) + abs(w) * self.L / 2.0     # = max(|v - wL/2|, |v + wL/2|)
            if m > self.v_roue_max:
                k = self.v_roue_max / m
                v, w = v * k, w * k
        return v, w

    # --- une iteration ----------------------------------------------------------
    def step(self, pose, dt):
        self.t += dt
        x, y, phi = pose
        x0, y0, phi0 = self.traj.start
        info = {"state": self.state}

        if self.state in ("ALIGN", "DRIVE"):
            dx, dy = x0 - x, y0 - y
            rho = math.hypot(dx, dy)
            # point de depart deja atteint (ou robot deja dessus) -> mise dans l'axe
            if rho < self.rho_stop:
                self.state = "TURN"
            else:
                alpha = wrap(math.atan2(dy, dx) - phi)
                if self.state == "ALIGN" and abs(alpha) < self.alpha_go:
                    self.state = "DRIVE"
                elif self.state == "DRIVE" and abs(alpha) > self.alpha_back:
                    self.state = "ALIGN"
                if self.state == "ALIGN":
                    w = math.copysign(max(abs(self.k_alpha * alpha), self.w_min), alpha)
                    v = 0.0
                else:
                    v = clip(self.k_rho * rho, self.v_min, self.vmax) * max(math.cos(alpha), 0.0)
                    w = self.k_alpha * alpha
                v, w = self._sat(v, w)
                info.update(state=self.state, xr=x0, yr=y0, phir=phi0)
                return v, w, info

        if self.state == "TURN":
            err = wrap(phi0 - phi)
            if abs(err) < self.phi_tol:
                self.state = "TRACK"
                self.t_engage = self.t
                self.s = 0.0
            else:
                w = math.copysign(max(abs(self.k_alpha * err), self.w_min), err)
                info.update(state="TURN", xr=x0, yr=y0, phir=phi0)
                return 0.0, self._sat(0.0, w)[1], info

        # --- TRACK ---
        if self.t_engage is None:
            self.t_engage = self.t
        ref = self.traj.ref(self.s)
        vd, wd, e = self.kanayama(pose, ref)
        self.s += dt
        v, w = self._sat(vd, wd)
        info.update(state="TRACK", xr=ref[0], yr=ref[1], phir=ref[2],
                    xe=e[0], ye=e[1], phie=e[2], vd=vd, wd=wd)
        return v, w, info


# ----------------------------------------------------------------------------
class CmdQuantizer:
    """Compense l'interface de commande du TurtleBot3 reel.

    Constat (essai v=0.129 -> vitesse reelle 0.120 ; w=0.509 -> 0.471 = effet de 0.50) : le robot
    convertit la commande en ENTIER de centiemes, tronque vers zero (int32(v * 100)). Une commande
    continue perd donc en moyenne ~0.005 m/s (4 % a 0.12 m/s) et ~0.005 rad/s.

    Modes :
      'none'  : envoie la commande telle quelle (comportement historique, biaisee)
      'round' : arrondit au centieme le plus proche (non biaise, erreur +/- 0.005)
      'sd'    : arrondi avec report de l'erreur d'un pas au suivant (la MOYENNE est exacte ;
                le robot alterne entre deux centiemes voisins, filtre par sa dynamique)
    On envoie le MILIEU de la case (k + 0.5)/100 : en virgule flottante 0.29 * 100 = 28.999...
    serait tronque a 28 par le robot ; (28.5 ou 29.5) / 100 ne risque rien.
    """
    def __init__(self, mode="none", step=0.01):
        if mode not in ("none", "round", "sd"):
            raise ValueError("quant_mode doit valoir none, round ou sd")
        self.mode, self.n = mode, round(1.0 / step)
        self.err = [0.0, 0.0]

    def _one(self, x, i):
        n = self.n
        if self.mode == "round":
            k = int(abs(x) * n + 0.5)
        else:                                    # 'sd'
            t = abs(x) + self.err[i]             # on travaille sur le module (le robot tronque vers zero)
            k = int(t * n + 1e-9)
            self.err[i] = t - k / n
        if k == 0:
            return 0.0
        return math.copysign((k + 0.5) / n, x)

    def __call__(self, v, w):
        if self.mode == "none":
            return v, w
        return self._one(v, 0), self._one(w, 1)


# ----------------------------------------------------------------------------
class Perturbation:
    """Perturbation injectee sur la commande ENVOYEE (avant quantification), pour les essais de
    robustesse sur le robot reel ET dans le simulateur (meme code).
    Dans la fenetre de temps de suivi [t0, t1) (secondes depuis l'engagement) :
        v' = v_gain * v + v_bias        w' = w_gain * w + w_bias
    - biais       : v_bias / w_bias (m/s, rad/s) = perturbation additive sur la commande
    - gain        : v_gain / w_gain < 1 = actionneur degrade (sol different, charge, batterie faible)
    - choc        : fenetre courte (t1 - t0 ~ 0.4 s) avec un biais
    - rafales     : period > 0 -> la perturbation n'agit que pendant `on` secondes au debut de chaque periode,
                    a t0, t0 + period, t0 + 2 period, ... tant que t < t1 (la fenetre [t0, t1) est decoupee en
                    rafales). period = 0 (defaut) : une seule fenetre continue [t0, t1), comme avant.
    """
    def __init__(self, t0=10.0, t1=25.0, v_bias=0.0, w_bias=0.0, v_gain=1.0, w_gain=1.0, period=0.0, on=0.0):
        self.t0, self.t1 = t0, t1
        self.v_bias, self.w_bias, self.v_gain, self.w_gain = v_bias, w_bias, v_gain, w_gain
        self.period, self.on = float(period), float(on)

    @property
    def active(self):
        return (self.v_bias, self.w_bias, self.v_gain, self.w_gain) != (0.0, 0.0, 1.0, 1.0)

    def en_cours(self, t):
        """True si la perturbation agit au temps de suivi t (dans la fenetre, et dans une rafale si period > 0)."""
        if not self.active:
            return False
        return fenetre_active(t, self.t0, self.t1, self.period, self.on)

    def __call__(self, v, w, t):
        if self.en_cours(t):
            return self.v_gain * v + self.v_bias, self.w_gain * w + self.w_bias
        return v, w


def fenetre_active(t, t0, t1, period=0.0, on=0.0):
    """Horaire d'une perturbation : True pendant [t0, t1) (period = 0) ou pendant les `on` premieres secondes de chaque
    periode a partir de t0 (period > 0). Une rafale qui commence avant t1 va jusqu'a son terme ou jusqu'a t1."""
    if not (t0 <= t < t1):
        return False
    if period <= 0.0:
        return True
    return ((t - t0) % period) < on


def debuts_rafales(t0, t1, period, tmax):
    """Instants de depart des rafales (temps de suivi) dans [t0, min(t1, tmax)) ; [t0] si period <= 0."""
    if period <= 0.0:
        return [t0] if t0 < min(t1, tmax) else []
    out, k = [], 0
    while t0 + k * period < min(t1, tmax) - 1e-9:
        out.append(t0 + k * period)
        k += 1
    return out

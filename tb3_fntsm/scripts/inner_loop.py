"""
inner_loop.py - boucle interne FNTSM ADAPTEE au TurtleBot3 reel (Python pur, sans ROS).

Rappel de l'article (Xie et al., 2021). Robot pilote en TENSION, modele du 2e ordre par axe :
        m v'' = alpha u - beta v' - zeta v + d
  surface FNTSM  s = e + lambda sig(e')^gamma , e = v - v_d , 1 < gamma < 2
  commande       u = u_eq + u_r
     u_eq = [ -m/(lambda gamma alpha) sig(e')^(2-gamma) + (m/alpha) v_d'' + (beta/alpha) v' + (zeta/alpha) v ]
     u_r  = -m ( k1 s + k2 sig(s)^rho ) ,  k_i = c_i * (borne d'incertitude) ,  0 < rho < 1

NOTRE robot (identifie le 13/11, essais d'echelon) est pilote en VITESSE (/cmd_vel) :
        tau y' = K u(t - td) - y + d        (1er ordre + retard ; K_lin = 0.997, K_ang = 0.947)
  -> la sortie y (vitesse) a un degre relatif 1 par rapport a la commande u : la derivee e' contient u.
     La surface s = e + lambda sig(e')^gamma devient algebriquement liee a u (boucle algebrique) :
     elle ne peut pas etre conservee telle quelle. Par reduction d'ordre, la surface terminale
     se reduit a   s = e = y - v_d   (le terme non singulier lambda sig(e')^gamma disparait).

ADAPTATION (ce qui est conserve / modifie) :
  - commande equivalente : meme principe (inversion du modele nominal pour annuler la dynamique) :
        u_eq = ( y + tau v_d' ) / K          [article : ... + (beta/alpha) v' + (zeta/alpha) v + ...]
  - terme robuste : on CONSERVE la loi d'atteinte rapide de l'article (lineaire + puissance fractionnaire)
        u_r  = -(tau / K) ( k1 e + k2 sig(e)^rho ),   rho = 0.8
    -> en boucle fermee (modele exact) :  e' = -k1 e - k2 sig(e)^rho : convergence en temps fini.
  - mesure : y vient de /odom, tres bruitee (+/- 22 %) : moyenne glissante sur 3 echantillons (a 20 Hz),
     et jamais de derivation de la mesure (l'article suppose l'acceleration mesuree).
  - lissage de sig(e)^rho pres de zero (seuil delta) : meme technique que pour l'article, ici delta
     = pas de quantification de la commande (0.01).
  - la commande envoyee passe ensuite par CmdQuantizer (tronquage au centieme du robot reel).
"""
import math


def sig(x, q):
    return math.copysign(abs(x) ** q, x)


def sigl(x, q, delta):
    """sig(x)^q, remplace par la droite x * delta^(q-1) pour |x| < delta (continue en delta)."""
    if delta <= 0:
        return sig(x, q)
    return x * delta ** (q - 1) if abs(x) < delta else sig(x, q)


class AxisFNTSM:
    """Boucle interne d'un axe (lineaire ou angulaire)."""

    def __init__(self, K, tau, k1, k2, rho=0.8, delta=0.01, ts=0.05,
                 use_meas_in_eq=False, dvd_tau=0.15, corr_max=None, corr_tau=0.0):
        self.corr_tau = corr_tau      # constante de temps (s) du filtre passe-bas sur la correction u_r ; 0 = aucun
        self.K, self.tau = K, tau
        self.k1, self.k2, self.rho, self.delta = k1, k2, rho, delta
        self.ts, self.use_meas, self.dvd_tau, self.corr_max = ts, use_meas_in_eq, dvd_tau, corr_max
        self.reset()

    def reset(self):
        self.vd_prev = None
        self.dvd = 0.0
        self.ur_f = 0.0

    def step(self, vd, y, dt=None):
        """vd : consigne de la boucle externe ; y : vitesse mesuree (filtree) ; dt : pas reel (s).
        Retourne (u, e)."""
        ts = self.ts if dt is None else max(0.02, min(0.10, dt))
        if self.vd_prev is None:
            self.vd_prev = vd
        raw = (vd - self.vd_prev) / ts                      # derivee de la consigne, filtree (1er ordre)
        self.dvd += ts / (self.dvd_tau + ts) * (raw - self.dvd)
        self.vd_prev = vd
        e = y - vd
        u_eq = ((y if self.use_meas else vd) + self.tau * self.dvd) / self.K
        u_r = -(self.tau / self.K) * (self.k1 * e + self.k2 * sigl(e, self.rho, self.delta))
        if self.corr_max is not None:                        # borne la correction (securite)
            u_r = max(-self.corr_max, min(self.corr_max, u_r))
        if self.corr_tau > 0:                                # lisse la correction : le bruit de la pose, qui entre
            self.ur_f += ts / (self.corr_tau + ts) * (u_r - self.ur_f)   # par v_d, n'est plus amplifie par (1 + tau k1)
            u_r = self.ur_f
        return u_eq + u_r, e


class MovingAverage3:
    """Moyenne glissante sur 3 echantillons : supprime l'oscillation de periode 3 de la vitesse /odom.
    Les valeurs aberrantes (|x| > limit) sont remplacees par la valeur precedente."""

    def __init__(self, limit):
        self.buf, self.limit = [], limit

    def __call__(self, x):
        if abs(x) > self.limit and self.buf:
            x = self.buf[-1]
        self.buf.append(x)
        self.buf = self.buf[-3:]
        return sum(self.buf) / len(self.buf)


class InnerLoop:
    """Boucle interne complete : un AxisFNTSM pour v et un pour w.
    Parametres par defaut = robot reel identifie (CO-ROBOT09, 13/11) : K_lin 0.997, tau 0.06 s ;
    K_ang 0.947, tau 0.09 s ; gains k1 = 5, k2 = 1.0 (compromis choisi en simulation)."""

    def __init__(self, Kv=0.997, tau_v=0.06, Kw=0.947, tau_w=0.09,
                 k1v=5.0, k2v=1.0, k1w=5.0, k2w=1.0, rho=0.8, delta=0.01, ts=0.05,
                 meas_eq=False, cmax_v=0.06, cmax_w=0.30, dvd_tau=0.15, corr_tau=0.0):
        self.av = AxisFNTSM(Kv, tau_v, k1v, k2v, rho, delta, ts, meas_eq, dvd_tau, cmax_v, corr_tau)
        self.aw = AxisFNTSM(Kw, tau_w, k1w, k2w, rho, delta, ts, meas_eq, dvd_tau, cmax_w, corr_tau)

    def reset(self):
        self.av.reset()
        self.aw.reset()

    def step(self, vd, wd, vm, wm, dt=None):
        """vd, wd : consignes de la boucle externe ; vm, wm : vitesses mesurees filtrees.
        Retourne (v_cmd, w_cmd) a envoyer (avant saturation roues et quantification)."""
        return self.av.step(vd, vm, dt)[0], self.aw.step(wd, wm, dt)[0]

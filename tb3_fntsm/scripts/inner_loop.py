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

EXTENSION PROPRE A NOTRE PROJET (hors article, a presenter comme telle) : observateur de perturbation (DOB).
Le resume de l'article ne mentionne aucun observateur : la perturbation y est rejetee par le seul terme
glissant. Or ce terme agit comme une correction proportionnelle (rejet statique e_avec/e_sans = 1/(1+tau(k1+k2|e|^(rho-1))),
mesure 0.61 sur le robot) : il n'annule jamais une perturbation constante. L'observateur estime la perturbation
equivalente a l'entree par le residu entre la vitesse mesuree et la sortie du modele nominal (K, td, tau) pilote
par la commande que le controleur a LUI-MEME envoyee :
        y_m = P_n u_envoyee ,  d_hat = Q(s) (y - y_m) / K ,  Q = 1/(dob_tau s + 1) ,  u = u_eq + u_r - d_hat
En regime etabli, d_hat = perturbation et l'erreur statique s'annule (action integrale implicite). Modele du
residu pilote par la commande AVANT perturbation (la perturbation est inconnue du controleur).
Variantes (parametre inner_loop du noeud) : ff (u_eq seul), fntsm (u_eq + u_r), dob (u_eq + DOB),
fntsm_dob (u_eq + u_r + DOB) : permet de separer ce qui vient de l'inversion du modele, du terme glissant et du DOB.
"""
import math
from collections import deque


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


class AxisDOB:
    """Observateur de perturbation d'un axe : residu y - P_n u filtre par Q = 1/(q_tau s + 1).
    P_n = retard pur td puis 1er ordre (K, tau), discretise exactement (entree constante par periode)."""

    SUB = 10                                               # sous-pas d'integration par periode de commande

    def __init__(self, K, td, tau, q_tau, ts=0.05, d_max=None, hold=0.5, ma=3):
        self.K, self.td, self.tau, self.q_tau, self.ts = K, td, tau, q_tau, ts
        self.d_max, self.hold, self.ma = d_max, hold, ma
        self.reset(0.0)

    def reset(self, y0=0.0):
        self.u_init = y0 / self.K                          # l'etat initial suppose le regime etabli a la vitesse mesuree
        self.hist = deque()                                # commandes par periode ; hist[i] <-> periode base + i
        self.base = 0                                      # numero de la periode de hist[0]
        self.k = 0                                         # nombre de periodes deja integrees
        self.ym = y0
        self.ymh = deque([y0] * self.ma, maxlen=self.ma)   # meme moyenne glissante que la mesure
        self.d_hat = 0.0
        self.t = 0.0

    def _u_at(self, j):
        if j < 0:
            return self.u_init
        return self.hist[j - self.base]

    def step(self, u_prev, y):
        """u_prev : commande appliquee pendant la periode qui vient de s'ecouler ; y : vitesse mesuree (filtree).
        Retourne d_hat (grandeur d'entree, meme unite que u)."""
        self.hist.append(u_prev)
        h = self.ts / self.SUB
        a = 1.0 - math.exp(-h / self.tau)
        for i in range(self.SUB):
            t_end = self.k * self.ts + (i + 1) * h
            j = int(math.floor((t_end - self.td) / self.ts - 1e-9))
            self.ym += a * (self.K * self._u_at(j) - self.ym)
        self.k += 1
        while self.base < self.k - int(math.ceil(self.td / self.ts)) - 3 and len(self.hist) > 1:
            self.hist.popleft()
            self.base += 1
        self.ymh.append(self.ym)
        ym_f = sum(self.ymh) / len(self.ymh)
        d_raw = (y - ym_f) / self.K
        self.t += self.ts
        self.d_hat += self.ts / (self.q_tau + self.ts) * (d_raw - self.d_hat)
        if self.d_max is not None:
            self.d_hat = max(-self.d_max, min(self.d_max, self.d_hat))
        return 0.0 if self.t < self.hold else self.d_hat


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
    """Boucle interne complete : un AxisFNTSM (+ un AxisDOB optionnel) pour v et pour w.
    Parametres par defaut = robot reel identifie (CO-ROBOT09, 13/11) : K_lin 0.997, td 0.11 s, tau 0.06 s ;
    K_ang 0.947, td 0.04 s, tau 0.09 s ; gains k1 = 5, k2 = 1.0 (compromis choisi en simulation).
    sliding=False : pas de terme glissant (variantes ff et dob) ; dob_tau > 0 : observateur actif."""

    def __init__(self, Kv=0.997, tau_v=0.06, Kw=0.947, tau_w=0.09,
                 k1v=5.0, k2v=1.0, k1w=5.0, k2w=1.0, rho=0.8, delta=0.01, ts=0.05,
                 meas_eq=False, cmax_v=0.06, cmax_w=0.30, dvd_tau=0.15, corr_tau=0.0,
                 sliding=True, dob_tau=0.0, td_v=0.11, td_w=0.04, dob_hold=0.5, dmax_v=0.06, dmax_w=0.30):
        if not sliding:
            k1v = k2v = k1w = k2w = 0.0
        self.av = AxisFNTSM(Kv, tau_v, k1v, k2v, rho, delta, ts, meas_eq, dvd_tau, cmax_v, corr_tau)
        self.aw = AxisFNTSM(Kw, tau_w, k1w, k2w, rho, delta, ts, meas_eq, dvd_tau, cmax_w, corr_tau)
        self.dob = None
        if dob_tau > 0:
            self.dob = (AxisDOB(Kv, td_v, tau_v, dob_tau, ts, dmax_v, dob_hold),
                        AxisDOB(Kw, td_w, tau_w, dob_tau, ts, dmax_w, dob_hold))
        self.d_hat = (0.0, 0.0)
        self._last = None
        self._init = None

    def reset(self, vm=0.0, wm=0.0):
        self.av.reset()
        self.aw.reset()
        self.d_hat = (0.0, 0.0)
        self._last = None
        if self.dob:
            self.dob[0].reset(vm)
            self.dob[1].reset(wm)

    def note_sent(self, v, w):
        """A appeler apres la saturation, AVANT la perturbation : commande reellement emise par le controleur
        (sert au modele de l'observateur). Sans appel, on utilise la sortie brute de step()."""
        self._last = (v, w)

    def step(self, vd, wd, vm, wm, dt=None):
        """vd, wd : consignes de la boucle externe ; vm, wm : vitesses mesurees filtrees.
        Retourne (v_cmd, w_cmd) a envoyer (avant saturation roues et quantification)."""
        uv, uw = self.av.step(vd, vm, dt)[0], self.aw.step(wd, wm, dt)[0]
        if self.dob:
            if self._last is None:                          # premier pas apres reset : pas de commande precedente
                self._last = (vm / self.av.K, wm / self.aw.K)
            dv = self.dob[0].step(self._last[0], vm)
            dw = self.dob[1].step(self._last[1], wm)
            self.d_hat = (dv, dw)
            uv, uw = uv - dv, uw - dw
        self._last = (uv, uw)
        return uv, uw

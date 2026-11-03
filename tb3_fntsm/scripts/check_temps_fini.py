#!/usr/bin/env python3
"""
Verifie numeriquement le temps fini de convergence sur la surface terminale s = 0 :
    e_dot = -sign(e) * (|e|/lambda)^(1/gamma)
et compare avec l'eq. (21) de l'article (exposant -1/gamma sur lambda)
et avec ma derivation (exposant +1/gamma).
"""
import numpy as np

def t_numerique(e0, lam, gam, dt=1e-6, tol=1e-9):
    e, t = e0, 0.0
    while abs(e) > tol:
        e += dt * (-np.sign(e) * (abs(e) / lam) ** (1 / gam))
        t += dt
    return t

def t_article(e0, lam, gam):      # eq. (21) telle qu'imprimee
    return lam ** (-1 / gam) / (1 - 1 / gam) * abs(e0) ** (1 - 1 / gam)

def t_derive(e0, lam, gam):       # ma derivation
    return lam ** (+1 / gam) / (1 - 1 / gam) * abs(e0) ** (1 - 1 / gam)

print(f"{'lam':>7} {'gam':>5} {'e0':>6} | {'numerique':>10} {'eq.(21)':>10} {'derive':>10}")
for lam, gam, e0 in [(0.015, 5/3, 0.1), (0.015, 5/3, 0.5), (0.009, 5/3, 0.2),
                     (0.5, 5/3, 0.2), (1.0, 1.5, 0.3), (2.0, 1.5, 0.3)]:
    print(f"{lam:7.3f} {gam:5.2f} {e0:6.2f} | {t_numerique(e0, lam, gam):10.4f} "
          f"{t_article(e0, lam, gam):10.4f} {t_derive(e0, lam, gam):10.4f}")

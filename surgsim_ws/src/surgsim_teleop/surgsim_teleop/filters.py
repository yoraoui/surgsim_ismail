"""Filtres numériques simples utilisés dans la boucle de téléopération."""
import math

import numpy as np


class LowPass:
    """Filtre passe-bas du 1er ordre (Euler implicite), vectoriel.

    y_k = y_{k-1} + a (x_k - y_{k-1}),  a = dt / (dt + 1/(2 pi fc))
    Utilisé pour : filtrage du tremblement physiologique (8-12 Hz) côté maître,
    lissage du bruit de contact (ODE) côté capteur d'effort.
    """

    def __init__(self, cutoff_hz, dim=3):
        self.fc = float(cutoff_hz)
        self.y = None
        self.dim = dim

    def reset(self, value=None):
        self.y = None if value is None else np.array(value, dtype=float)

    def __call__(self, x, dt):
        x = np.asarray(x, dtype=float)
        if self.y is None or self.fc <= 0.0:
            self.y = x.copy()
            return self.y
        tau = 1.0 / (2.0 * math.pi * self.fc)
        a = dt / (dt + tau)
        self.y = self.y + a * (x - self.y)
        return self.y


def saturate_norm(v, max_norm):
    """Sature la norme d'un vecteur en conservant sa direction."""
    n = float(np.linalg.norm(v))
    if n > max_norm > 0.0:
        return v * (max_norm / n)
    return v


def deadband(v, threshold):
    """Zone morte sur la norme (supprime le bruit résiduel quand il n'y a pas de contact)."""
    n = float(np.linalg.norm(v))
    if n <= threshold:
        return np.zeros_like(v)
    return v * ((n - threshold) / n)

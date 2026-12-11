"""Deterministic R1/R2 traces shared by Python, native parity and glue tests.

A cook attends cycling heat through 600 s, then leaves a cooling pan. The dip
is a reading perturbation, not reheating. Noise is OU-correlated (sigma .5 C,
tau 5 s), not independent per-frame noise. All time constants are seconds.
"""
import math
import random


def dip_start(tau):
    """After the first genuine-cooling crossing plus its 300 s deadline."""
    return 600.0 + max(450.0, tau * 0.12 + 330.0)


def cooling_trace(tau, dip=3.0, width=15.0, noise=False, end=None):
    rng = random.Random(12)
    corr = 0.0
    a = math.exp(-0.25 / 5.0)
    shape = (0.2857, 0.7143, 1.0, 0.7143, 0.2857, 0.0)
    end = end or (600.0 + tau * math.log((220.0 - 22.0) / (75.0 - 22.0)) + 15)
    for k in range(int(end * 4) + 1):
        t = k * 0.25
        if t < 120:
            temp = 25 + 185 * t / 120
        elif t < 600:
            x = ((t - 120) % 48) / 8
            i = int(x)
            temp = 210 + 35 * (shape[i] + (shape[(i + 1) % 6] - shape[i]) * (x - i))
        else:
            temp = 22 + (219.9995 - 22) * math.exp(-(t - 600) / tau)
        if dip_start(tau) <= t < dip_start(tau) + width:
            temp -= dip
        if noise:
            corr = a * corr + math.sqrt(1 - a * a) * 0.5 * rng.gauss(0, 1)
        yield t + 1000.0, temp + corr, t < 600

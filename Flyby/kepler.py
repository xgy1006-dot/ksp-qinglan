import numpy as np
from numpy import sqrt, cos, sin, cross


def dot(x, y):
    return (x * y).sum(axis=-1)


def length(x):
    return sqrt(dot(x, x))


def mul(x, s):
    return x * np.asarray(s)[..., None]


def unit(x):
    return mul(x, 1 / length(x))


def elements(r, v, mu):
    h = cross(r, v)
    evec = cross(v, h) / mu - unit(r)
    e = length(evec)
    x = unit(np.where((e < 1e-12)[..., None], r, evec))
    y = unit(cross(h, x))
    p = dot(h, h) / mu
    f = np.arctan2(dot(r, y), dot(r, x))
    return x, y, e, p, f


def mean(e, f):
    # Mean anomaly for an ellipse or a hyperbola, relative to periapsis.
    s = sqrt(abs(1 - e * e)) * sin(f) / (1 + e * cos(f))
    return np.where(
        e < 1,
        np.arctan2(s, (e + cos(f)) / (1 + e * cos(f))) - e * s,
        e * s - np.arcsinh(s),
    )


def state(x, y, e, p, f, mu):
    r = mul(mul(x, cos(f)) + mul(y, sin(f)), p / (1 + e * cos(f)))
    v = mul(mul(y, e + cos(f)) - mul(x, sin(f)), sqrt(mu / p))
    return r, v


def outbound(r, v, mu, radius):
    x, y, e, p, f = elements(r, v, mu)
    end = np.arccos((p / radius - 1) / e)
    dt = (mean(e, end) - mean(e, f)) * sqrt(abs(p / (1 - e * e)) ** 3 / mu)
    return *state(x, y, e, p, end, mu), dt, p / (1 + e)


def drift(r, v, mu, dt):
    # Elliptic Kepler propagation.
    x, y, e, p, f = elements(r, v, mu)
    a = p / (1 - e * e)
    m = mean(e, f) + dt * sqrt(mu / a**3)
    E = m + e * sin(m)
    for _ in range(9):
        E -= (E - e * sin(E) - m) / (1 - e * cos(E))
    return state(x, y, e, p, np.arctan2(sqrt(1 - e * e) * sin(E), cos(E) - e), mu)

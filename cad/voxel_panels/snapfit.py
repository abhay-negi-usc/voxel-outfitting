"""First-order force estimates for the fastening elements (cantilever snap-fits, ball
detents, latches). Classic snap-fit design-guide relations (e.g. Bayer / BASF):

  cantilever, constant section:   eps = 3*y*c/L^2      P = 3*E*I*y/L^3
  mating / separation force:      W = P * (mu + tan(a)) / (1 - mu*tan(a))
      a = ramp angle measured from the insertion axis (90 deg -> self-locking)

These are order-of-magnitude design numbers for comparing architectures; FDM parts vary a
lot with print orientation, so treat them as ranges to be checked by a pull test.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, asdict

MATERIALS = {
    # E [MPa], allowable strain for repeated snap use (conservative for FDM), friction vs PLA
    "PETG (FDM)": dict(E=2000.0, eps_allow=0.025, mu=0.30),
    "PA12 (MJF/SLS)": dict(E=1700.0, eps_allow=0.040, mu=0.25),
}


def segment_section(R: float, h: float) -> tuple[float, float, float]:
    """Circular segment of radius R and height h (leg of a split pin).
    Returns (chord width w, second moment about centroid parallel to chord I, outer-fibre
    distance c). Parabolic-segment approximation, good for h << R."""
    w = 2 * math.sqrt(max(R**2 - (R - h) ** 2, 0.0))
    I = 8.0 / 175.0 * w * h**3
    c = 0.6 * h
    return w, I, c


def rect_section(w: float, t: float) -> tuple[float, float, float]:
    return w, w * t**3 / 12.0, t / 2


def wedge_factor(angle_deg: float, mu: float) -> float:
    if angle_deg >= 89.9:
        return math.inf
    ta = math.tan(math.radians(angle_deg))
    den = 1 - mu * ta
    return math.inf if den <= 0 else (mu + ta) / den


@dataclass
class CantileverResult:
    L: float
    y: float
    strain_pct: float
    strain_ok: bool
    deflect_force_N: float
    insert_force_N: float       # per beam
    retain_force_N: float       # per beam (inf -> limited by barb shear, i.e. permanent)
    n_beams: int
    total_insert_N: float
    total_retain_N: float

    def as_dict(self):
        return asdict(self)


def cantilever(L: float, y: float, I: float, c: float, n_beams: int, material: str,
               lead_deg: float, return_deg: float) -> CantileverResult:
    m = MATERIALS[material]
    eps = 3 * y * c / L**2
    P = 3 * m["E"] * I * y / L**3
    wi = P * wedge_factor(lead_deg, m["mu"])
    wr = P * wedge_factor(return_deg, m["mu"])
    return CantileverResult(L=L, y=y, strain_pct=100 * eps, strain_ok=eps <= m["eps_allow"],
                            deflect_force_N=P, insert_force_N=wi, retain_force_N=wr,
                            n_beams=n_beams, total_insert_N=wi * n_beams,
                            total_retain_N=wr * n_beams)


def ball_detent(spring_N: float, n_balls: int, contact_axial: float = 0.8,
                contact_radial: float = 0.6, mu: float = 0.2) -> dict:
    """Ball plunger snapping over the square end of the boss bore. With the ball geometry
    chosen in concept C3 the contact normal is a 3-4-5 direction (radial 0.6, axial 0.8).
    Push-in and pull-out are symmetric because the bore entry is also an unchamfered edge."""
    frictionless = spring_N * contact_axial / contact_radial
    with_mu = spring_N * (contact_axial + mu * contact_radial) / (contact_radial - mu * contact_axial)
    return dict(spring_N=spring_N, n_balls=n_balls,
                per_ball_N=(frictionless, with_mu),
                total_N=(frictionless * n_balls, with_mu * n_balls))


def frame_bar_capacity(load_N: float, span: float, a: float, bar: float = 5.0,
                       sigma_allow: float = 30.0) -> dict:
    """Bending check for a 5x5 PLA frame bar loaded by a hook at distance a from one node
    (both ends treated as fixed). Returns peak stress and the utilisation."""
    b = span - a
    M = load_N * a * b**2 / span**2                      # fixed-fixed, off-centre point load
    S = bar * bar**2 / 6
    sigma = M / S
    return dict(load_N=load_N, span=span, a=a, sigma_MPa=sigma, util=sigma / sigma_allow)

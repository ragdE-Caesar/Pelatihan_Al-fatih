import math

def lokyIK(x, y, z, L0=0.045, L1=0.025, L2=0.055, L3=0.08675):
    pinggul = -(math.atan2(y, x))

    r = math.hypot(x, y)
    r2 = math.hypot(r-L1, z)
    alpha = math.atan2(z, r-L1)
    cos_beta = (L2**2 + r2**2 - L3**2) / (2.0 * L2 * r2)
    beta = math.acos(max(-1.0, min(1.0, cos_beta)))
    paha = alpha + beta

    if r2 == 0:
        r2 = 1e-6

    cos_t = math.cos((L2**2 + L3**2 - r2**2) / (2.0 * L2 * L3)) 
    kering = -(max(-1.0, min(1.0, cos_t)) - math.pi * 0.5)

    return pinggul, paha, kering

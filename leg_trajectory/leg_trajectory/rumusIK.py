import math

def rumus_ik_leg(x, y, z, L0=0.45, L1=0.25, L2=0.55, L3=0.8875):
    pinggul = math.atan2(y, x)

    r = math.hypot(x, y) - L1
    z_rel = z + L0

    sin_kering = (r**2 + z_rel**2 - L2**2 - L3**2) / (2.0 * L2 * L3)
    kering = math.asin(sin_kering)

    alpha = math.atan2(z_rel, r)
    beta = math.atan2(
        -L3 * math.cos(kering),
        L2 + L3 * math.sin(kering),
    )
    paha = alpha - beta

    return pinggul, paha, kering

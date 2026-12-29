import math


def rumus_ik_leg(x, y, z, L0=0.45, L1=0.25, L2=0.55, L3=0.8875):
    # 1. Sudut pinggul (Roll/Yaw tergantung sumbu joint di URDF)
    pinggul = math.atan2(y, x)

    # 2. Jarak efektif pada bidang paha-kering
    r = math.hypot(x, y) - L1
    z_rel = z + L0  # Sesuaikan dengan panjang link pinggul
    d = math.hypot(r, z_rel)

    # Clamp agar tidak math domain error
    cos_kering = (d**2 - L2**2 - L3**2) / (2.0 * L2 * L3)
    cos_kering = max(-1.0, min(1.0, cos_kering))

    # Sudut tekukan murni dari posisi lurus (0 sampai pi)
    kering_murni = math.acos(cos_kering)

    # 3. Sudut paha
    alpha = math.atan2(z_rel, r)
    beta = math.atan2(
        L3 * math.sin(kering_murni),
        L2 + L3 * math.cos(kering_murni),
    )
    paha = alpha + beta  # Gunakan (+ beta) untuk konfigurasi lutut ke atas/siku

    # 4. Offset 90 derajat (pi/2) untuk kering karena posisi 0 di gambar membentuk siku-siku
    kering = (math.pi / 2.0) - kering_murni

    return pinggul, paha, kering

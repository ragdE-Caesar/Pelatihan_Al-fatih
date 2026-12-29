import math

from leg_trajectory.bezier_c import Bezier
from leg_trajectory.rumusIK import rumus_ik_leg
import numpy as np
import pytest


L0 = 0.45
L1 = 0.25
L2 = 0.55
L3 = 0.8875


def forward_kinematics(angles):
    pinggul, paha, kering = angles
    radial = L1 + L2 * math.cos(paha) + L3 * math.sin(paha + kering)
    z = -L0 + L2 * math.sin(paha) - L3 * math.cos(paha + kering)
    return radial * math.cos(pinggul), radial * math.sin(pinggul), z


def test_ik_matches_urdf_for_entire_gait_path():
    points = Bezier(
        np.array([0.55, -0.45, -1.5]),
        np.array([0.55, -0.2, -1.35]),
        np.array([0.55, 0.2, -1.35]),
        np.array([0.55, 0.45, -1.5]),
        100,
    )
    limits = (
        (-math.pi / 4.0, math.pi / 4.0),
        (-math.pi / 4.0, 0.0),
        (-math.pi / 4.0, math.pi / 4.0),
    )

    for target in points:
        angles = rumus_ik_leg(*target)
        assert all(
            lower <= angle <= upper
            for angle, (lower, upper) in zip(angles, limits)
        )
        assert forward_kinematics(angles) == pytest.approx(target, abs=1e-9)


@pytest.mark.parametrize(
    ('target', 'joint_name'),
    [
        (
            (
                L1 + L2 * math.cos(-0.1) + L3 * math.sin(-1.0),
                0.0,
                -L0 + L2 * math.sin(-0.1) - L3 * math.cos(-1.0),
            ),
            'joint_kering',
        ),
        ((0.55, -0.45, -1.2), 'joint_paha'),
    ],
)
def test_ik_rejects_targets_outside_urdf_joint_limits(target, joint_name):
    with pytest.raises(ValueError, match=joint_name):
        rumus_ik_leg(*target)

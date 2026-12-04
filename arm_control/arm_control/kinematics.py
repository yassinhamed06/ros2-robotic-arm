import math

BASE_HEIGHT = 0.071
L1 = 0.100
L2 = 0.128
L3 = 0.070
TOOL_LENGTH = 0.110
GRASP_LENGTH = 0.0825


def forward_kinematics(joint_angles, tool_length=TOOL_LENGTH):

    q1, q2, q3, q4 = joint_angles

    r = (
        L2 * math.cos(q2)
        + L3 * math.cos(q2 + q3)
        + tool_length * math.cos(q2 + q3 + q4)
    )

    x = r * math.cos(q1)
    y = r * math.sin(q1)

    z = (
        BASE_HEIGHT + L1
        - L2 * math.sin(q2)
        - L3 * math.sin(q2 + q3)
        - tool_length * math.sin(q2 + q3 + q4)
    )

    return x, y, z


JOINT_LIMITS = [
    (-math.pi/4, math.pi/4),
    (-math.pi/4, math.pi/4),
    (-1.57, 1.57),
    (-1.57, 1.57)
]


def inverse_kinematics(x, y, z,
                       tool_length=TOOL_LENGTH,
                       pitch=None):

    r = math.hypot(x, y)
    h = BASE_HEIGHT + L1 - z

    if r < 1e-6:
        raise ValueError("Base singularity")

    q1 = math.atan2(y, x)

    pitches = [pitch] if pitch is not None else [0.0]

    if pitch is None:
        for deg in range(1, 181):
            pitches.extend([
                math.radians(deg),
                -math.radians(deg)
            ])

    for phi in pitches:

        rw = r - tool_length * math.cos(phi)
        hw = h - tool_length * math.sin(phi)

        D = (
            rw**2 + hw**2 - L2**2 - L3**2
        ) / (2 * L2 * L3)

        if D < -1.000000001 or D > 1.000000001:
            continue

        D = max(-1.0, min(1.0, D))

        for q3 in [math.acos(D), -math.acos(D)]:

            q2 = math.atan2(hw, rw) - math.atan2(
                L3 * math.sin(q3),
                L2 + L3 * math.cos(q3)
            )

            q4 = phi - q2 - q3

            q = [q1, q2, q3, q4]
            q = [math.atan2(math.sin(a),
                            math.cos(a)) for a in q]

            if not all(
                low <= a <= high
                for a, (low, high) in zip(q, JOINT_LIMITS)
            ):
                continue

            if abs(q[2]) < 1e-4 and abs(q[3]) < 1e-4:
                continue

            position = forward_kinematics(q, tool_length)

            if math.dist(position, (x, y, z)) < 1e-6:
                return q

    raise ValueError("No valid IK solution")

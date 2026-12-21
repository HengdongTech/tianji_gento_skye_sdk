"""Draw the FR3 joint axes and flange singularities from the nominal Craig MDH model."""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Ellipse
from numpy import cos, pi, sin

# Franka FCI: https://frankarobotics.github.io/docs/robot_specifications.html
# Metres, radians. The last MDH row is the fixed flange, not an eighth joint.
a, b, d, h = 0.0825, 0.316, 0.384, 0.088
MDH = [
    (0, 0, 0.333),
    (0, -pi / 2, 0),
    (0, pi / 2, b),
    (a, pi / 2, 0),
    (-a, -pi / 2, d),
    (0, pi / 2, 0),
    (h, pi / 2, 0),
    (0, 0, 0.107),
]
LOWER = np.array([-2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508])
UPPER = np.array([2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508])
ELBOW = -0.467002423653011
WX = a * (1 - cos(ELBOW)) - d * sin(ELBOW)
RANK4_Q6 = pi - np.arcsin(h * sin(ELBOW) / WX)


def coupled_q6(q4):
    """One inverse-sine branch; check the other branch and limits separately."""
    A = a * cos(q4) + b * sin(q4)
    B = b * cos(q4) - a * sin(q4)
    return pi - np.arcsin(-h * A / (d * A + a * B))


POSES = [
    ("O", "伸直但满秩", [0, 0.6, 0, ELBOW, 1.2, pi / 2, 0], 6),
    ("A", "肘部伸直", [0, 0.6, 0, ELBOW, 0, pi / 2, 0], 5),
    ("B+", "肘腕耦合", [0, -0.4, 0, -1.8, pi / 2, coupled_q6(-1.8), 0], 5),
    ("B−", "肘腕耦合", [0, 0.75, 0, -0.4, -pi / 2, coupled_q6(-0.4), 0], 5),
    ("C", "肩部耦合", [-pi / 2, 0, pi / 2, -1.6, 0, 2.25, 0], 5),
    ("D", "肩肘交点", [0, 0, 0, ELBOW, 0, RANK4_Q6, 0], 4),
]


def frames(q):
    """Return base, frames 1–7 and flange, all expressed in the base."""
    transforms = [np.eye(4)]
    for (x, alpha, z), theta in zip(MDH, [*q, 0], strict=True):
        c, s, ca, sa = cos(theta), sin(theta), cos(alpha), sin(alpha)
        step = np.array(
            [
                [c, -s, 0, x],
                [ca * s, ca * c, -sa, -z * sa],
                [sa * s, sa * c, ca, z * ca],
                [0, 0, 0, 1],
            ]
        )
        transforms.append(transforms[-1] @ step)
    return np.array(transforms)


def jacobian(q):
    """Spatial velocity [angular; linear] at the flange origin."""
    T = frames(q)
    axes = T[1:8, :3, 2]  # Craig MDH uses z_i, not z_(i-1).
    arms = T[-1, :3, 3] - T[1:8, :3, 3]
    return np.vstack((axes.T, np.cross(axes, arms).T))


def reduced_matrix(q):
    """Remove the independent shoulder rotations after moving the twist to S."""
    T = frames(q)
    axes = T[4:8, :3, 2]
    moments = np.cross(T[4:8, :3, 3] - T[1, :3, 3], axes).T
    if q[1] == 0:
        return np.vstack((axes @ T[1, :3, 0], moments))
    return moments


def shoulder_q3(q4, q5, q6):
    """All C solutions in the q3 limits; None means every q3 is a solution."""
    def det(q3):
        return np.linalg.det(reduced_matrix([0, 0, q3, q4, q5, q6, 0]))

    alpha, beta = det(0), det(pi / 2)
    if np.hypot(alpha, beta) < 1e-14:
        return None
    roots = np.arctan2(-alpha, beta) + pi * np.arange(-1, 2)
    return roots[(LOWER[2] < roots) & (roots < UPPER[2])]


def check(q, expected):
    """Check every column against central differences of the flange pose."""
    q = np.asarray(q, dtype=float)
    assert np.all((LOWER < q) & (q < UPPER))
    J = jacobian(q)
    R = frames(q)[-1, :3, :3]
    for j, delta in enumerate(1e-6 * np.eye(7)):
        derivative = (frames(q + delta)[-1] - frames(q - delta)[-1]) / 2e-6
        skew = derivative[:3, :3] @ R.T
        omega = skew[[2, 0, 1], [1, 2, 0]]
        np.testing.assert_allclose(
            J[:, j], np.r_[omega, derivative[:3, 3]], atol=1e-8, rtol=0
        )
    s = np.linalg.svd(J, compute_uv=False)
    rank = np.count_nonzero(s > 1e-10)
    assert rank == expected, (q, s)
    reduced = reduced_matrix(q)
    assert rank == 6 - len(reduced) + np.linalg.matrix_rank(reduced, tol=1e-10)
    return rank, s


INK, ARM, JOINT, TOOL = "#142F46", "#326789", "#AC4314", "#007264"


def arm_path(T):
    """Base to wrist, including the negative x4 offset before the z5 translation."""
    p = T[:, :3, 3]
    bend = p[4] - a * T[4, :3, 0]
    np.testing.assert_allclose(p[5] - bend, d * T[5, :3, 2], atol=1e-12)
    return np.vstack((p[[0, 2, 3, 4]], bend, p[5]))


def callout(ax, point, text, position, color, size=12, gap=9):
    ax.annotate(
        text, xy=point, xytext=position, color=color, weight="bold",
        fontsize=size, ha="center", va="center",
        arrowprops=dict(arrowstyle="-", lw=1.4, color=color, shrinkB=gap),
    )


def make_joint_figure(*, bent=False):
    """Draw the dimensioned reference or the original bent pose, viewed from −Y."""
    degrees = [0, -45, 0, -135, 0, 90, 45] if bent else [0, 0, 0, -90, 0, 90, 0]
    q = np.deg2rad(degrees)
    check(q, 6)
    T = frames(q)
    points = T[:, [0, 2], 3]
    axes = T[:, :3, 2]
    np.testing.assert_allclose(T[:, 1, 3], 0, atol=1e-12)
    arm = arm_path(T)[:, [0, 2]]
    bend = arm[-2]
    if bent:
        # In this pose J3 points up-left and the O3 → E offset points up-right.
        np.testing.assert_allclose(points[3] - points[2], b * np.array([-1, 1]) / np.sqrt(2))
        np.testing.assert_allclose(points[4] - points[3], a * np.array([1, 1]) / np.sqrt(2))
        title = "弯臂姿势下的七根转轴"
        xlim = (-0.52, 0.59)
        labels = [(-0.15, 0.16), (-0.19, 0.30), (-0.31, 0.425), (0.005, 0.54),
                  (0.015, 0.83), (0.20, 0.83), (0.465, 0.68), (0.46, 0.505)]
        footer = "J3 指向左上方，J5 水平向右。J4 上方的折点是连杆偏置，不是额外的关节。"
        filename = "fr3_joint_axes_bent.png"
    else:
        np.testing.assert_allclose(
            1000 * points[[2, 3, 4, 6, 7, 8]],
            [[0, 333], [0, 649], [82.5, 649], [466.5, 731.5],
             [554.5, 731.5], [554.5, 624.5]],
            atol=1e-9,
        )
        title = "对照尺寸图看七根转轴"
        xlim = (-0.28, 0.83)
        labels = [(-0.15, 0.16), (0.21, 0.333), (-0.15, 0.49), (0.24, 0.53),
                  (0.24, 0.855), (0.49, 0.855), (0.70, 0.70), (0.65, 0.515)]
        footer = "本例 J1 与 J3 同轴，法兰雅可比仍为秩 6。"
        filename = "fr3_joint_axes.png"
    # Both reference poses have the same forearm orientation, not the same J3 axis.
    np.testing.assert_allclose(bend - points[4], [0, a], atol=1e-12)
    np.testing.assert_allclose(points[6] - bend, [d, 0], atol=1e-12)
    fig = plt.figure(figsize=(13.2, 8.1), facecolor="white")
    fig.text(0.045, 0.923, f"Franka FR3  |  {title}",
             fontsize=23, weight="bold", color=INK)
    fig.text(0.045, 0.863, "沿基座 +Y 方向观察    ·    J1–J7 对应尺寸图的 A1–A7    ·    箭头、圈点和圈叉标出正轴",
             fontsize=14, color=ARM)
    ax = fig.add_axes([0.025, 0.105, 0.59, 0.73])
    ax.set(xlim=xlim, ylim=(-0.07, 0.96), aspect="equal")
    ax.set_axis_off()
    ax.plot([-0.12, 0.12], [0, 0], lw=2, color=INK)
    for segment, color, fill in [
        (arm, ARM, "#CFE1EE"), (points[6:], TOOL, "#C3E9DF")
    ]:
        for width, stroke in [(22, color), (17, fill)]:
            ax.plot(*segment.T, lw=width, color=stroke, solid_capstyle="butt")
    ax.add_patch(Ellipse((0, 0.012), 0.18, 0.041, color=INK, zorder=3))
    ax.text(0.0, -0.052, "基座", ha="center", color=INK, size=13)

    # Place each arrow inside its own link, not at the shared frame origin.
    for i, start, end in [
        (1, points[0], points[2]),
        (3, points[2], points[3]),
        (5, bend, points[5]),
        (7, points[7], points[8]),
    ]:
        np.testing.assert_allclose((end - start) / np.linalg.norm(end - start),
                                   axes[i, [0, 2]], atol=1e-12)
        middle = (start + end) / 2
        delta = (end - start) * (0.32 if i == 7 else 0.26)
        ax.annotate("", xy=middle + delta, xytext=middle - delta, zorder=3,
                    arrowprops=dict(arrowstyle="-|>", color=INK, lw=2.6,
                                    mutation_scale=16, shrinkA=0, shrinkB=0))
        callout(ax, middle, f"J{i}", labels[i - 1], INK, 16, 12)
    for i in (3, 7):
        ax.plot(*points[i], "o", ms=12, mfc="white", mec=INK, mew=2, zorder=4)
    for i, color in [(2, INK), (4, JOINT), (6, TOOL)]:
        assert np.isclose(abs(axes[i, 1]), 1)
        ax.plot(*points[i], "o", ms=21, mfc="white", mec=color, mew=2, zorder=4)
        marker = "x" if axes[i, 1] > 0 else "o"
        ax.plot(*points[i], marker, ms=10 if marker == "x" else 6,
                color=color, mew=2, zorder=5)
    ax.plot(*points[8], "D", ms=11, mfc=INK, mec="white", zorder=4)
    callout(ax, points[2], "J2  肩 S", labels[1], INK, 16, 12)
    callout(ax, points[4], "J4  肘 E", labels[3], JOINT, 16, 12)
    callout(ax, points[6], "J6  腕 W", labels[5], TOOL, 16, 12)
    callout(ax, points[8], "法兰 F", labels[7], INK, 14)
    for i in (3, 7):
        offset = [-0.054, 0.012] if bent and i == 3 else [0, 0.047]
        ax.text(*(points[i] + offset), rf"$O_{i}$",
                ha="center", color=INK, size=12)
    if bent:
        x = -0.34
        for z in [points[4, 1], bend[1]]:
            ax.plot([x, bend[0] - 0.03], [z, z], ":", lw=1.2, color=JOINT)
        ax.annotate("", xy=(x, bend[1]), xytext=(x, points[4, 1]),
                    arrowprops=dict(arrowstyle="|-|", lw=1.4, color=JOINT,
                                    shrinkA=0, shrinkB=0))
        ax.text(x - 0.025, bend[1] - a/2, "82.5 mm", color=JOINT,
                va="center", ha="right", fontsize=12)
        ax.text(bend[0] + d/2, bend[1] - 0.075, "384 mm", color=ARM,
                ha="center", fontsize=12)
    base_x = -0.40 if bent else 0.20
    for name, tip in [("+X", (base_x + 0.15, 0.065)), ("+Z", (base_x, 0.215))]:
        ax.annotate("", xy=tip, xytext=(base_x, 0.065),
                    arrowprops=dict(arrowstyle="->", lw=1.6, color=ARM))
        ax.text(tip[0], tip[1] + 0.02, name, color=ARM, ha="center", size=12)
    for x, marker, name in [(0.505, "x", "入纸面  +Y"), (0.715, "o", "出纸面  −Y")]:
        if bent:
            x -= 0.3
        ax.plot(x, 0.13, "o", ms=16, mfc="white", mec=INK, mew=1.6)
        ax.plot(x, 0.13, marker, ms=8 if marker == "x" else 4, color=INK, mew=1.6)
        ax.text(x, 0.065, name, fontsize=12, color=INK, ha="center")

    names = [
        ("基座回转", "绕竖直轴转动整条手臂"),
        ("肩部俯仰", "抬起或放低上臂"),
        ("上臂自转", "绕上臂轴改变肘的朝向"),
        ("肘部屈伸", "改变肩与腕之间的距离"),
        ("前臂自转", "绕前臂轴改变第 6 轴朝向"),
        ("腕部俯仰", "改变法兰轴的指向"),
        ("法兰自转", "绕末轴转动工具"),
    ]
    for i, (name, description) in enumerate(names, 1):
        y = 0.77 - (i - 1) * 0.098
        color = JOINT if i == 4 else TOOL if i == 6 else INK
        fig.text(0.64, y, f"J{i} / A{i}   {name}", color=color, size=15, weight="bold")
        fig.text(0.95, y, rf"$q_{i} = {degrees[i-1]}^\circ$", ha="right",
                 size=14, color=color)
        fig.text(0.64, y - 0.038, description, color=ARM, size=12.5)
    fig.text(0.045, 0.044, "右手拇指指向正轴，四指弯曲方向为关节角增大方向。    "
             + footer, color=INK, size=13)
    fig.savefig(Path(__file__).with_name(filename), dpi=160)
    plt.close(fig)


def draw_arm(ax, T, label, top=False):
    """Project the same offset-aware skeleton into the XZ and XY planes."""
    plane = [0, 1] if top else [0, 2]
    p = T[:, :3, 3][:, plane]
    arm = arm_path(T)[:, plane]
    ax.set_aspect("equal")
    ax.set_axis_off()
    if top:
        # Magnify the wrist without changing its orientation or the XY aspect.
        p = p - p[6]
        ax.set(xlim=(-0.15, 0.18), ylim=(-0.145, 0.145))
        ax.axhline(0, color="#B6C7D0", lw=0.8)
        ax.axvline(0, color="#B6C7D0", lw=0.8)
        ax.text(0.5, 1.0, "腕部  XY", transform=ax.transAxes,
                ha="center", fontsize=9, color=ARM)
        ax.plot(*p[6:].T, color=TOOL, lw=2.5)
        ax.plot(*p[7], "o", ms=5, mec=INK, mfc="white")
        ax.plot(*p[6], "s", ms=7, mec=TOOL, mfc="white", mew=1.5)
        ax.plot(*p[8], "D", ms=6, mec="white", mfc=INK)
        return
    else:
        ax.set(xlim=(-0.22, 0.93), ylim=(-0.08, 1.27))
        ax.plot([-0.17, 0.88], [0, 0], color="#B6C7D0", lw=1)
        ax.add_patch(Ellipse((0, 0.01), 0.20, 0.046, color=INK, zorder=3))
        ax.plot([0.62, 0.82], [0.06, 0.06], color=INK, lw=1.5, marker="|")
        ax.text(0.72, 0.09, "20 cm", ha="center", fontsize=9, color=INK)

    for segment, color, fill, width in [
        (arm, ARM, "#CFE1EE", 10),
        (p[6:], TOOL, "#C3E9DF", 8),
    ]:
        for lw, stroke in [(width, color), (width - 3, fill)]:
            ax.plot(*segment.T, color=stroke, lw=lw,
                    solid_capstyle="butt", solid_joinstyle="round")
    if label in ("O", "A", "D"):
        ax.plot(*p[[2, 6]].T, "--", color=INK, lw=1.6)
    if label in ("C", "D"):
        ax.plot([0, 0], [0.06, 0.87], "--", color="#915D00", lw=2)
    ax.plot(*p[[3, 7]].T, "o", ms=5.5, mec=INK, mfc="white", mew=1.2)
    for i, marker, color in [(2, "o", INK), (4, "o", JOINT), (6, "s", TOOL)]:
        ax.plot(*p[i], marker, ms=13, mec=color, mew=2, mfc="white")
    ax.plot(*p[8], "D", ms=9, mec="white", mfc=INK)
    callout(ax, p[2], "肩 S", (-0.21, 0.23), INK)
    elbow_offset = [0.24, -0.12] if label == "B+" else [0.18, -0.16]
    callout(ax, p[4], "肘 E", p[4] + elbow_offset, JOINT)
    wrist_offset = [0.23, -0.09] if label == "D" else [0.12, -0.22]
    callout(ax, p[6], "腕 W", p[6] + wrist_offset, TOOL)


def make_figure():
    fig, axes = plt.subplots(2, 3, figsize=(14.4, 12.2), facecolor="white")
    fig.subplots_adjust(left=0.025, right=0.975, top=0.835, bottom=0.135,
                        hspace=0.52, wspace=0.06)
    fig.text(0.045, 0.947, "Franka FR3  |  哪些姿势会让法兰雅可比掉秩？",
             color=INK, weight="bold", fontsize=23)
    fig.text(0.045, 0.901, "同尺度侧视 XZ   /   右上角为腕部俯视放大图   /   关节角单位：rad",
             color=ARM, fontsize=13)
    for x, marker, color, name in [
        (0.65, "o", INK, "肩 S"), (0.73, "o", JOINT, "肘 E"),
        (0.81, "s", TOOL, "腕 W"), (0.90, "D", INK, "法兰"),
    ]:
        fig.add_artist(plt.Line2D([x], [0.91], transform=fig.transFigure,
                       marker=marker, ms=10, mec=color, mew=2,
                       mfc=INK if marker == "D" else "white"))
        fig.text(x + 0.014, 0.901, name, fontsize=12, color=INK)

    for ax, (label, title, q, expected) in zip(axes.flat, POSES, strict=True):
        rank, s = check(q, expected)
        print(label, "q =", q, "rank =", rank, "singular values =", s)
        T = frames(q)
        draw_arm(ax, T, label)
        draw_arm(ax.inset_axes([0.60, 0.73, 0.52, 0.27]), T, label, top=True)
        ax.text(-0.12, 1.055, f"{label}   {title}", transform=ax.transAxes,
                color=INK, fontsize=16, weight="bold")
        ax.text(1.11, 1.055, f"秩 {rank}", transform=ax.transAxes, ha="right",
                color=TOOL if rank == 6 else JOINT, fontsize=16, weight="bold")
        caption = {
            "O": r"$q_4=e,\quad q_5=1.2$",
            "A": r"$q_4=e,\quad q_5=0$",
            "B+": r"$q_4=-1.8,\ q_5=+\pi/2,\ q_6\approx %.4f$" % q[5],
            "B−": r"$q_4=-0.4,\ q_5=-\pi/2,\ q_6\approx %.4f$" % q[5],
            "C": r"$q_2=0,\quad q_3=\pi/2,\quad q_5=0$",
            "D": r"$q_2=q_3=q_5=0,\ q_4=e,\ q_6\approx %.4f$" % q[5],
        }[label]
        ax.text(0.5, -0.02, caption, transform=ax.transAxes, ha="center",
                va="top", color=INK, fontsize=12.5)
        weakest = r"\qquad ".join(
            rf"\sigma_{i}" + (r"\approx 0" if value < 1e-10 else f"={value:.4g}")
            for i, value in enumerate(s[-2:], 5)
        )
        ax.text(0.5, -0.125, f"${weakest}$", transform=ax.transAxes,
                ha="center", va="top", color=ARM, fontsize=12)
    fig.text(0.045, 0.033, "e = −0.467002423653011 rad    |    深蓝虚线：肩腕连线    ·    棕色虚线：第 1、3 轴重合    ·    小白圈："
             "O₃、O₇    ·    σ₅、σ₆：最小的两个奇异值",
             color=ARM, fontsize=12)
    fig.savefig(Path(__file__).with_suffix(".png"), dpi=160, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    with plt.rc_context({"font.family": ["DejaVu Sans", "Noto Sans CJK JP"]}):
        make_joint_figure()
        make_joint_figure(bent=True)
        make_figure()

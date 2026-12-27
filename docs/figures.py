"""Draws the figures of README.md and docs/how-it-works.md from the files in docs/data.

    python docs/figures.py        (needs numpy and matplotlib)
"""
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Arc, Circle, Polygon, Rectangle

HERE = Path(__file__).resolve().parent
INCH = 100  # pixels; the page shows the figures 846 pixels wide

# --- Style: serif type, boxed axes, light grid, two muted colours ---

BASE = {
    "font.family": "STIXGeneral", "mathtext.fontset": "stix", "font.size": 10, "axes.labelsize": 10.5,
    "xtick.labelsize": 9.5, "ytick.labelsize": 9.5, "legend.fontsize": 9.5,
    "axes.linewidth": .8, "lines.linewidth": 1.3, "lines.markersize": 4, "patch.linewidth": .8,
    "xtick.direction": "in", "ytick.direction": "in", "xtick.top": True, "ytick.right": True,
    "xtick.major.width": .8, "ytick.major.width": .8, "xtick.major.size": 3.5, "ytick.major.size": 3.5,
    "axes.grid": True, "grid.linewidth": .5, "axes.axisbelow": True,
    "legend.fancybox": False, "legend.framealpha": 1, "legend.borderpad": .35, "legend.handlelength": 1.8,
    "svg.fonttype": "path", "svg.hashsalt": "figures", "figure.dpi": INCH, "savefig.transparent": True,
}
THEMES = {
    "light": dict(ink="#000000", soft="#8a8a8a", grid="#d9d9d9", fill="#ececec", paper="#ffffff", blue="#33608c", red="#a8383b"),
    "dark": dict(ink="#e6edf3", soft="#8b949e", grid="#2f353d", fill="#262c34", paper="#0d1117", blue="#86b0dc", red="#e08a8a"),
}


def use(theme):
    c = THEMES[theme]
    plt.rcParams.update(BASE)
    plt.rcParams.update({
        "text.color": c["ink"], "axes.labelcolor": c["ink"], "axes.edgecolor": c["ink"], "xtick.color": c["ink"],
        "ytick.color": c["ink"], "grid.color": c["grid"], "legend.edgecolor": c["soft"], "legend.facecolor": c["paper"],
        "axes.facecolor": "none", "hatch.color": c["soft"],
    })
    return c


def save(fig, name, theme):
    fig.savefig(HERE / f"{name}-{theme}.svg", metadata={"Date": None})
    plt.close(fig)


def canvas(width, height):
    return plt.figure(figsize=(width / INCH, height / INCH))


def place(fig, x, y, w, h, **more):
    """An axes at a place given in pixels from the top left corner."""
    W, H = fig.get_size_inches() * INCH
    return fig.add_axes([x / W, 1 - (y + h) / H, w / W, h / H], **more)


def below(fig, x, y, text):
    """The label of a part of the figure, centred on x."""
    W, H = fig.get_size_inches() * INCH
    fig.text(x / W, 1 - y / H, text, ha="center", va="baseline", fontsize=10.5)


def read(name):
    with open(HERE / "data" / name, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def arrow(ax, a, b, color, width=1.1, head=7, style="-|>", **more):
    ax.annotate("", xy=b, xytext=a, arrowprops=dict(arrowstyle=style, color=color, lw=width, shrinkA=0, shrinkB=0,
                                                    mutation_scale=head, **more))


# --- Geometry ---

SHOT_START, SHOT_END = (-.65, .15), (-.45, .10)  # shoulder and elbow in radians, as in shot_math.h


def arm_points(shoulder, elbow, offset=.2):
    """Joints 2 to 4, the end of the camera and its pitch, from the vendor's model of the arm. Metres, x forward, z up."""
    wrist = offset - shoulder - elbow
    x, z, lean = .054, .1875, -shoulder
    points = [(x, z)]
    for length, turn in ((.105, elbow), (.0975, wrist), (.075, 0)):
        x, z = x + length * np.sin(lean), z + length * np.cos(lean)
        points.append((x, z))
        lean += turn
    return np.array(points), np.pi / 2 - lean


def floor_plan(cell=.05):
    """A made-up map: a room of 7.2 m x 6.4 m and a corridor of 1.8 m. 1 is a wall, 0 free, -1 unknown."""
    grid = -np.ones((int(9.2 / cell), int(11 / cell)))
    at = lambda v: int(round(v / cell))
    for x0, y0, x1, y1 in ((.4, .4, 7.8, 7), (7.7, .4, 9.7, 8.8)):
        grid[at(y0):at(y1), at(x0):at(x1)] = 1
        grid[at(y0 + .1):at(y1 - .1), at(x0 + .1):at(x1 - .1)] = 0
    grid[at(.4):at(7), at(7.7):at(7.8)] = 1
    grid[at(3):at(4), at(7.7):at(7.8)] = 0  # the door
    grid[at(.5):at(1.2), at(.5):at(3)] = 1  # a desk
    grid[at(6.2):at(6.9), at(5):at(7)] = 1  # a cupboard
    return grid, cell


def free_distance(grid, cell, x, y, angle):
    """freeDistance() of shot_math.h."""
    free = 0
    for k in range(int(10 / cell)):
        d = k * cell
        i, j = int((y + d * np.sin(angle)) / cell), int((x + d * np.cos(angle)) / cell)
        if not (0 <= i < grid.shape[0] and 0 <= j < grid.shape[1]) or grid[i, j] != 0:
            break
        free = d
    return free


def base(ax, x, y, heading, c, length=.5, width=.38, **more):
    """The outline of the base, seen from above, with a mark at the front."""
    turn = np.array([[np.cos(heading), -np.sin(heading)], [np.sin(heading), np.cos(heading)]])
    box = np.array([(-1, -1), (1, -1), (1, 1), (-1, 1)]) * (length / 2, width / 2)
    ax.add_patch(Polygon(box @ turn.T + (x, y), closed=True, fc=c["paper"], ec=c["ink"], lw=1.1, zorder=4, **more))
    front = np.array([(.5, .28), (.5, -.28), (.82, 0)]) * (length / 2, width / 2) * (1, 1.4)
    ax.add_patch(Polygon(front @ turn.T + (x, y), closed=True, fc=c["ink"], ec="none", zorder=5))


def geometry(theme):
    c = use(theme)
    fig = canvas(846, 300)

    # (a) The orbit, seen from above
    a = place(fig, 2, 22, 278, 232)
    a.set(xlim=(-3.32, 2.1), ylim=(-2.26, 2.26), aspect="equal")
    a.axis("off")
    a.add_patch(Circle((0, 0), 2, fill=False, ec=c["soft"], ls=(0, (4, 3)), lw=.9))
    robot, bearing = np.array([-2.18, -1.12]), np.radians(-19)
    towards = np.arctan2(-robot[1], -robot[0])
    psi = towards - bearing
    forward, left = np.array([np.cos(psi), np.sin(psi)]), np.array([-np.sin(psi), np.cos(psi)])
    a.plot([robot[0], 0], [robot[1], 0], color=c["ink"], lw=.9)
    arrow(a, robot, robot + 1.5 * forward, c["ink"], 1, 8)
    arrow(a, robot, robot + 1.02 * left, c["blue"], 1.6, 9)
    base(a, *robot, psi, c)
    a.text(*(robot + 1.62 * forward + (.02, .02)), "$x_b$", ha="center", va="center")
    a.text(*(robot + 1.02 * left + (-.02, .2)), "$v_y = v_s$", color=c["blue"], ha="center", va="center")
    a.add_patch(Arc(robot, 2.0, 2.0, theta1=np.degrees(towards), theta2=np.degrees(psi), color=c["red"], lw=1.1))
    middle = (towards + psi) / 2
    a.text(*(robot + 1.2 * np.array([np.cos(middle), np.sin(middle)])), "$\\theta$", color=c["red"], ha="center", va="center", fontsize=12)
    a.text(-.8, -.66, "$\\rho$", fontsize=12, ha="center", va="center")
    a.add_patch(Arc(robot, .95, .95, theta1=np.degrees(psi) + 205, theta2=np.degrees(psi) + 330, color=c["blue"], lw=1.3))
    end = np.radians(np.degrees(psi) + 330)
    tip = robot + .475 * np.array([np.cos(end), np.sin(end)])
    arrow(a, tip - .02 * np.array([-np.sin(end), np.cos(end)]), tip + .09 * np.array([-np.sin(end), np.cos(end)]), c["blue"], 1.3, 8)
    a.text(robot[0] + .1, robot[1] - .78, "$\\omega$", color=c["blue"], ha="center", va="center", fontsize=12)
    out = 2 * np.array([np.cos(np.radians(38)), np.sin(np.radians(38))])
    a.plot([0, out[0]], [0, out[1]], color=c["soft"], lw=.9)
    a.text(.62, .78, "$r$", ha="center", va="center", fontsize=12)
    a.add_patch(Circle((0, 0), .11, fc=c["ink"], ec="none", zorder=5))
    a.text(.12, -.32, "person", ha="center", va="center")
    for angle in (150, 95):
        q, d = np.radians(angle), .05
        p = 2 * np.array([np.cos(q), np.sin(q)])
        arrow(a, p - d * np.array([np.sin(q), -np.cos(q)]), p + d * np.array([np.sin(q), -np.cos(q)]), c["soft"], .9, 8)

    # (b) The free-space test
    b = place(fig, 298, 14, 300, 251)
    grid, cell = floor_plan()
    shade = {-1: c["fill"], 0: c["paper"], 1: c["ink"]}
    picture = np.array([[matplotlib.colors.to_rgb(shade[int(v)]) for v in row] for row in grid])
    b.imshow(picture, origin="lower", extent=(0, grid.shape[1] * cell, 0, grid.shape[0] * cell), interpolation="nearest")
    b.set(xlim=(0, 11), ylim=(0, 9.2), xticks=[], yticks=[])
    b.grid(False)
    for (x, y, h), name, color, shot_name in (((4.1, 3.65, np.radians(20)), "A", c["blue"], "orbit"),
                                              ((8.72, 6.1, np.radians(90)), "B", c["red"], "track")):
        d = [free_distance(grid, cell, x, y, h + k * np.pi / 2) for k in range(4)]
        for k in range(4):
            u = np.array([np.cos(h + k * np.pi / 2), np.sin(h + k * np.pi / 2)])
            arrow(b, (x, y), (x, y) + d[k] * u, color, 1.1, 7)
        base(b, x, y, h, c, .62, .48)
        print(f"  {name}: front, left, back, right = {[round(v, 2) for v in d]}, least {min(d):.2f} m -> {'orbit' if min(d) > 2 else 'track'}")
    b.text(5.6, 4.62, "$d_1$", color=c["blue"]); b.text(3.2, 5.0, "$d_2$", color=c["blue"], ha="right")
    b.text(2.4, 2.5, "$d_3$", color=c["blue"]); b.text(4.85, 2.2, "$d_4$", color=c["blue"])
    b.text(4.45, 3.1, "A", fontsize=11, fontweight="bold"); b.text(9.0, 5.35, "B", fontsize=11, fontweight="bold")

    # (c) The arm, seen from the side
    e = place(fig, 656, 14, 184, 204)
    e.set(xlim=(0, .325), ylim=(.13, .4903), aspect="equal", xlabel="$x_b$ (m)", ylabel="$z$ (m)",
          xticks=(0, .1, .2, .3), yticks=(.2, .3, .4))
    e.add_patch(Rectangle((0, .13), .19, .0575, fc=c["fill"], ec=c["ink"], lw=.9, zorder=2))
    e.text(.095, .157, "base", ha="center", va="center", zorder=3)
    for pose, color, width, name in ((SHOT_START, c["soft"], 1.8, "start"), (SHOT_END, c["ink"], 2.2, "end")):
        points, pitch = arm_points(*pose)
        e.plot(points[:, 0], points[:, 1], color=color, lw=width, zorder=4, solid_joinstyle="round")
        e.plot(points[:3, 0], points[:3, 1], "o", color=color, mfc=c["paper"], ms=6, mew=1.2, zorder=5)
        lens = points[-1]
        print(f"  pitch at the {name} of the move: {np.degrees(pitch):.1f} deg, camera {lens[1]:.2f} m above the floor")
        if name == "end":
            arrow(e, lens, lens + .075 * np.array([np.cos(pitch), np.sin(pitch)]), c["red"], 1.3, 8)
            e.plot([lens[0], lens[0] + .075], [lens[1]] * 2, color=c["ink"], lw=.8, ls=(0, (2, 2)))
            e.add_patch(Arc(lens, .1, .1, theta1=0, theta2=np.degrees(pitch), color=c["red"], lw=1.1))
            e.text(lens[0] + .066, lens[1] + .0135, "$\\alpha$", color=c["red"], ha="center", va="center", fontsize=12)
            for k, (dx, dy) in enumerate(((-.021, .017), (-.021, .008), (-.016, .018))):
                e.text(points[k][0] + dx, points[k][1] + dy, f"$q_{k + 2}$", ha="center", va="center", zorder=6)
        else:
            e.text(points[2][0] + .03, points[2][1] - .022, "start", color=c["soft"], ha="center", va="center")

    for x, text in ((141, "(a) Orbit"), (448, "(b) Free-space test"), (748, "(c) Arm")):
        below(fig, x, 292, text)
    save(fig, "geometry", theme)


# --- The parts and their signals ---

def system(theme):
    c = use(theme)
    W, H = 846, 262
    fig = canvas(W, H)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, W), ylim=(H, 0))
    ax.axis("off")

    def box(x, y, w, h, text, fill=None, size=10):
        ax.add_patch(Rectangle((x, y - h / 2), w, h, fc=fill or c["paper"], ec=c["ink"], lw=.9, zorder=3))
        ax.text(x + w / 2, y, text, ha="center", va="center", fontsize=size, zorder=4, linespacing=1.15)

    def signal(points, label=None, at=None, ha="center"):
        for p, q in zip(points[:-2], points[1:-1]):
            ax.plot([p[0], q[0]], [p[1], q[1]], color=c["ink"], lw=.9, zorder=2, solid_capstyle="projecting")
        arrow(ax, points[-2], points[-1], c["ink"], .9, 8)
        if label:
            ax.text(*at, label, ha=ha, va="center", fontsize=9.6, family="cmtt10", linespacing=1.3)

    A, B, C, D = 34, 104, 174, 236
    ax.add_patch(Rectangle((352, 3), 306, 256, fc=c["fill"], ec="none", zorder=0))
    ax.text(362, 212, "this repository", style="italic", fontsize=10, va="center")
    for y, name in ((A, "2D lidar"), (139, "RGB-D camera"), (D, "Arm camera")):
        box(1, y, 98, 34, name)
    box(150, A, 98, 34, "AMCL")
    box(150, B, 98, 34, "Gesture node")
    box(150, C, 98, 34, "Body tracker")
    box(366, (A + B) / 2, 112, B - A + 34, "")
    ax.text(422, 58, "Shot selection", ha="center", va="center", zorder=4)
    ax.text(422, 81, "$\\min_i\\, d_i > 2$ m", ha="center", va="center", zorder=4)
    box(536, A, 110, 34, "Arm trajectory")
    box(536, C, 110, 34, "Base controller")
    box(536, D, 110, 32, "Recorder")
    box(747, A, 98, 34, "6-DoF arm")
    box(747, C, 98, 34, "Mecanum base")
    box(747, D, 98, 32, "Video file")

    signal([(99, A), (150, A)])
    signal([(99, 139), (124, 139), (124, B), (150, B)])
    signal([(99, 139), (124, 139), (124, C), (150, C)])
    signal([(248, A), (366, A)], "/map  /tf", (307, A - 10))
    signal([(248, B), (366, B)], "/mode", (307, B - 10))
    signal([(248, C), (536, C)], "/body_posture", (302, C - 10))
    signal([(478, A), (536, A)])
    signal([(478, B), (591, B), (591, C - 17)])
    ax.text(584, B - 10, "orbit / track", ha="right", va="center", fontsize=9.5, style="italic")
    signal([(646, A), (747, A)], "/arm_teleop\n30 Hz", (698, A - 0.5))
    signal([(646, C), (747, C)], "/cmd_vel\n20 Hz", (698, C - 0.5))
    signal([(99, D), (536, D)], "/usb_cam/image_raw", (225, D - 10))
    signal([(646, D), (747, D)])
    save(fig, "system", theme)


# --- A recorded shot ---

def play(name, theme, parts):
    """Adds moving parts to a saved figure. Without animation, they stay at their first place."""
    path = HERE / f"{name}-{theme}.svg"
    text = path.read_text(encoding="utf-8")
    path.write_text(text.replace("</svg>", "\n".join(parts) + "\n</svg>"), encoding="utf-8")


def moving(inside, seconds, translate, rotate=None):
    """An SVG group that runs through a list of places, and turns if there is a list of angles."""
    def group(inside, kind, steps):
        return (f'<g transform="{kind}({steps[0]})"><animateTransform attributeName="transform" type="{kind}" '
                f'values="{";".join(steps)}" dur="{seconds}s" repeatCount="indefinite"/>{inside}</g>')

    if rotate is not None:
        inside = group(inside, "rotate", [f"{angle:.1f}" for angle in rotate])
    return group(inside, "translate", [f"{x:.2f} {y:.2f}" for x, y in translate])


def shot(theme):
    c = use(theme)
    d = read("orbit.csv")
    # The arm gets into position for 2 s before the base starts. Time counts from the start of the base.
    t, x, y, heading = d["seconds"] - 2, d["x"], d["y"], np.unwrap(np.radians(d["heading_deg"]))
    bearing = np.degrees(np.angle(np.exp(1j * (np.arctan2(-y, -x) - heading))))
    fig = canvas(846, 352)
    now = np.arange(-1, 33.01, .5)  # the moments of the animation, which runs four times as fast

    def points(axes, u, v):
        """Places in an axes as SVG coordinates, which count in 1/72 inch from the top left corner."""
        axes.apply_aspect()
        at = axes.transData.transform(np.column_stack([np.interp(now, t, u), np.interp(now, t, v)])) * 72 / INCH
        return np.column_stack([at[:, 0], fig.get_size_inches()[1] * 72 - at[:, 1]])

    ax = place(fig, 48, 12, 330, 276)
    ax.set(xlim=(-2.75, 2.75), ylim=(-2.3, 2.3), xlabel="$x$ (m)", ylabel="$y$ (m)", aspect="equal")
    ax.add_patch(Circle((0, 0), 2, fill=False, ec=c["soft"], ls=(0, (4, 3)), lw=.9))
    during = (t >= 0) & (t <= 30)
    ax.plot(x[during], y[during], color=c["blue"], lw=1.8, label="path of the robot")
    for s, dx, dy, ha in ((0, -.1, -.42, "right"), (10, -.42, .1, "right"), (20, .36, .1, "left"), (30, .16, -.42, "left")):
        i = np.argmin(abs(t - s))
        ax.plot(x[i], y[i], "o", color=c["blue"], ms=4.5)
        ax.text(x[i] + dx, y[i] + dy, f"{s} s", ha=ha, fontsize=9.5)
    ax.plot(0, 0, "+", color=c["ink"], ms=9, mew=1.4)
    ax.text(0, -.3, "person", ha="center", fontsize=9.5)
    ax.plot([], [], color=c["soft"], ls=(0, (4, 3)), lw=.9, label="2 m from the person")
    ax.legend(loc="center", bbox_to_anchor=(.5, .25), frameon=False, labelspacing=.25)
    below(fig, 213, 344, "(a) Seen from above")

    # The base and the view of its camera, 60 degrees wide as in simulated_room.py
    metre = 330 / 5.5 * 72 / INCH
    far = 1.5 * metre
    view = f'M0 0L{far * np.cos(np.pi / 6):.2f} {-far / 2:.2f}A{far:.2f} {far:.2f} 0 0 1 {far * np.cos(np.pi / 6):.2f} {far / 2:.2f}Z'
    robot = (f'<path d="{view}" fill="{c["blue"]}" fill-opacity=".22"/>'
             f'<rect x="-10.8" y="-8.2" width="21.6" height="16.4" fill="{c["paper"]}" stroke="{c["ink"]}" stroke-width="1.1"/>'
             f'<path d="M4.6 -4.2L9 0L4.6 4.2Z" fill="{c["ink"]}"/>')
    seconds = (now[-1] - now[0]) / 4
    parts = [moving(robot, seconds, points(ax, x, y), -np.degrees(np.interp(now, t, heading)))]

    rows = [("distance\n(m)", d["distance"], (1.97, 2.17), (2.0, 2.1)),
            ("bearing\n(deg)", bearing, (-3.4, 1.4), (-2, 0)),
            ("speed\n(m/s)", d["sideways_speed"], (-.04, .26), (0, .2)),
            ("camera\ntilt (deg)", d["camera_tilt_deg"], (-1, 31), (0, 15, 30))]
    for k, (label, values, limits, ticks) in enumerate(rows):
        a = place(fig, 462, 12 + k * 70, 370, 64)
        a.plot(t, values, color=c["blue"])
        a.set(xlim=(-3, 33), ylim=limits, yticks=ticks, xticks=range(0, 31, 5))
        a.set_ylabel(label, labelpad=4, fontsize=10, linespacing=1.05)
        a.yaxis.set_label_coords(-.085, .5)
        for s in (0, 30):
            a.axvline(s, color=c["ink"], lw=.9, ls=(0, (4, 3)))
        if k == 0:
            a.axhline(2.008, color=c["red"], lw=1, ls=(0, (1.5, 1.5)))
            a.text(15, 2.035, "predicted: 2.008 m", color=c["red"], fontsize=9.5, ha="center")
        if k < 3:
            a.tick_params(labelbottom=False)
        else:
            a.set_xlabel("time (s)", labelpad=1)
        parts.append(moving(f'<circle r="2.9" fill="{c["ink"]}"/>', seconds, points(a, t, values)))
    below(fig, 647, 344, "(b) Recorded in the simulator")
    save(fig, "shot", theme)
    play("shot", theme, parts)


# --- Closed-loop accuracy ---

def accuracy(theme):
    c = use(theme)
    fig = canvas(846, 292)
    w, h, top = 214, 206, 12
    lefts = (54, 338, 620)

    a = place(fig, lefts[0], top, w, h)
    d = read("orbit_start.csv")
    starts = sorted(set(d["start_m"]))
    for s, style in zip(starts, ((0, (4, 2)), (0, (1.5, 1.5)), "-", (0, (1.5, 1.5)), (0, (4, 2)))):
        i = d["start_m"] == s
        a.plot(d["seconds"][i], d["range_m"][i] - 2, color=c["red"] if s > 2 else c["ink"] if s == 2 else c["blue"], ls=style,
               label=f"from {s:.1f} m")
    a.set(xlim=(0, 6), ylim=(-.65, .65), xlabel="time (s)", ylabel="distance error (m)", yticks=(-.6, -.3, 0, .3, .6))
    a.legend(loc="lower right", fontsize=9, labelspacing=.15, handlelength=2.2)

    b = place(fig, lefts[1], top, w, h)
    d = read("orbit_speed.csv")
    v = np.linspace(0, .55, 100)
    b.plot(v, 1000 * v ** 2 / (1.0 * 2.5 * 2.0), color=c["red"], ls=(0, (4, 2)), label="predicted")
    b.plot(d["speed_mps"], 1000 * d["range_error_m"], "o", color=c["blue"], mfc="none", mew=1.2, label="simulation")
    b.set(xlim=(0, .55), ylim=(0, 62), xlabel="speed of the orbit (m/s)", ylabel="steady distance error (mm)")
    b.legend(loc="upper left")

    e = place(fig, lefts[2], top, w, h)
    d = read("follow_walk.csv")
    speeds = sorted(set(d["walk_mps"]))
    lag = [d["range_m"][(d["walk_mps"] == s) & (d["seconds"] > 15)].mean() - 2 for s in speeds]
    v = np.linspace(0, .65, 100)
    e.plot(v, v / .8, color=c["red"], ls=(0, (4, 2)), label="predicted")
    e.axhspan(0, .08, color=c["fill"], lw=0, label="dead band")
    e.plot(speeds, lag, "o", color=c["blue"], mfc="none", mew=1.2, label="simulation")
    e.set(xlim=(0, .65), ylim=(0, .85), xlabel="speed of the person (m/s)", ylabel="steady lag (m)")
    e.legend(loc="upper left")

    for x, text in zip(lefts, ("(a) Start at the wrong distance", "(b) Orbit", "(c) Following")):
        below(fig, x + w / 2, 284, text)
    save(fig, "accuracy", theme)


if __name__ == "__main__":
    for theme in THEMES:
        geometry(theme)
        system(theme)
        shot(theme)
        accuracy(theme)

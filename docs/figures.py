#!/usr/bin/env python3
"""Draws the figures of the README.

    python3 -m pip install fonttools
    python3 docs/figures.py
"""

import csv
import math
from pathlib import Path

from svgfigure import Figure, text_width

HERE = Path(__file__).resolve().parent
ACCENT = {"light": dict(accent="#a93a46", pale="#f4e3e5", body="#dfe4ea"),
          "dark": dict(accent="#e07a83", pale="#3b2329", body="#2c343d")}
THEMES = ("light", "dark")


def polar(x, y, length, degrees):
    """A point at some distance and angle. Angles count from the right, counter-clockwise as seen on the page."""
    return x + length * math.cos(math.radians(degrees)), y - length * math.sin(math.radians(degrees))


def arc(x, y, r, start, end, **_):
    x0, y0 = polar(x, y, r, start)
    x1, y1 = polar(x, y, r, end)
    return f"M{x0:.2f} {y0:.2f}A{r:g} {r:g} 0 {int(abs(end - start) > 180)} {int(end < start)} {x1:.2f} {y1:.2f}"


def view(f, x, y, length, degrees, half=21, fill="pale", stroke="accent", dash=None):
    """What a camera sees: a pale cone with thin edges."""
    a, b = polar(x, y, length, degrees + half), polar(x, y, length, degrees - half)
    f.path(f"M{x:.2f} {y:.2f}L{a[0]:.2f} {a[1]:.2f}A{length:g} {length:g} 0 0 1 {b[0]:.2f} {b[1]:.2f}Z", fill=fill)
    for end in (a, b):
        f.line(x, y, *end, stroke=stroke, width=.8, dash=dash)


# ---------------------------------------------------------------- the robot and the person

SHOT_START, SHOT_END = (-.65, .15), (-.45, .10)  # shoulder and elbow, in radians, as in shot_math.h


def arm_points(shoulder, elbow, offset=.2):
    """Joints 2 to 4 and the direction of the camera, from the vendor's model of the arm. Metres, x forward, z up."""
    wrist = offset - shoulder - elbow
    x, z, lean = .054, .1875, -shoulder
    points = [(x, z)]
    for length, turn in ((.105, elbow), (.0975, wrist)):
        x, z = x + length * math.sin(lean), z + length * math.cos(lean)
        points.append((x, z))
        lean += turn
    return points, 90 - math.degrees(lean)


def arm(f, at, scale, pose, stroke="ink", fill="paper", width=1.25, dash=None):
    points, tilt = arm_points(*pose)
    joints = [at(*p) for p in points]
    r = .0125 * scale
    for (x0, y0), (x1, y1) in zip(joints, joints[1:]):
        dx, dy = x1 - x0, y1 - y0
        n = math.hypot(dx, dy)
        px, py = -dy / n * r * .8, dx / n * r * .8
        f.lines([(x0 + px, y0 + py), (x1 + px, y1 + py), (x1 - px, y1 - py), (x0 - px, y0 - py)], close=True,
                stroke=stroke, fill=fill, width=width, dash=dash)
    for x, y in joints:
        f.circle(x, y, r, stroke=stroke, fill=fill, width=width)
    # The camera sits at the end of the arm and looks along it.
    x, y = joints[-1]
    with f.group(x, y, -tilt):
        f.line(r, 0, .034 * scale, 0, stroke=stroke, width=width)
        f.rect(.034 * scale, -.019 * scale, .042 * scale, .038 * scale, 1.5, stroke=stroke, fill=fill, width=width)
        f.lines([(.076 * scale, -.009 * scale), (.090 * scale, -.014 * scale), (.090 * scale, .014 * scale),
                 (.076 * scale, .009 * scale)], close=True, stroke=stroke, fill=fill, width=width)
    return polar(x, y, .090 * scale, tilt), tilt


def base(f, at, scale, width=1.25, detail=True):
    """The Mecanum base with the depth camera on its mast, from the side."""
    s = scale
    x, y = at(-.062, .385)
    f.lines([at(-.062, .10), at(-.062, .385)], stroke="ink", width=width * 1.6)
    f.rect(x - .022 * s, y - .036 * s, .062 * s, .030 * s, 1, stroke="ink", fill="paper", width=width)
    f.circle(x + .024 * s, y - .021 * s, .007 * s, fill="ink")
    x, y = at(-.128, .156)
    f.rect(x, y, .215 * s, .012 * s, .5, stroke="ink", fill="paper", width=width)
    for post in (-.115, .072):
        f.lines([at(post, .10), at(post, .144)], stroke="ink", width=width)
    x, y = at(-.135, .102)
    f.rect(x, y, .282 * s, .056 * s, 2 if detail else 1, stroke="ink", fill="paper", width=width)
    x, y = at(.034, .1875)
    f.rect(x, y, .040 * s, .0315 * s, .5, stroke="ink", fill="paper", width=width)
    for wheel in (.095, -.078):
        x, y = at(wheel, .038)
        f.circle(x, y, .038 * s, stroke="ink", fill="paper", width=width)
        if detail:
            f.circle(x, y, .013 * s, stroke="ink", width=width * .8)
            for i in range(9):  # the rollers of a Mecanum wheel
                a, b = polar(x, y, .018 * s, 40 * i), polar(x, y, .033 * s, 40 * i + 16)
                f.line(*a, *b, stroke="ink", width=width * .8)


JOINTS = dict(head=(0, 1.60), neck=(0, 1.41), shoulder=(.19, 1.38), elbow=(.37, 1.17), hand=(.16, 1.00), waist=(0, 1.13),
              root=(0, .93), hip=(.10, .90), knee=(.125, .49), foot=(.14, .06))
BONES = [("neck", "shoulder"), ("shoulder", "elbow"), ("elbow", "hand"), ("root", "hip"), ("hip", "knee"), ("knee", "foot")]


def person(f, x, floor, scale, dots=1.7):
    """Seen from the front, hands on the hips, with the joints that body tracking finds."""
    def at(name, side=1):
        jx, jz = JOINTS[name]
        return x + side * jx * scale, floor - jz * scale

    for side in (1, -1):
        for a, b, thick in (("shoulder", "elbow", .10), ("elbow", "hand", .085), ("hip", "knee", .15), ("knee", "foot", .115)):
            f.line(*at(a, side), *at(b, side), stroke="body", width=thick * scale)
    f.lines([at("shoulder"), at("hip"), at("hip", -1), at("shoulder", -1)], close=True, fill="body", stroke="body",
            width=.11 * scale)
    f.circle(*at("head"), .118 * scale, fill="body")
    for side in (1, -1):
        for a, b in BONES:
            f.line(*at(a, side), *at(b, side), width=1.1)
    f.lines([at("head"), at("neck"), at("waist"), at("root")], stroke="ink", width=1.1)
    for name in JOINTS:
        for side in ((1,) if JOINTS[name][0] == 0 else (1, -1)):
            f.circle(*at(name, side), dots, fill="ink")
    return at("waist")


def robot_top(f, x, y, degrees, size=1.0, stroke="ink", fill="paper"):
    with f.group(x, y, -degrees, size):
        for wx in (-4.2, 4.2):
            for wy in (-5.6, 5.6):
                f.rect(wx - 2.4, wy - 1.3, 4.8, 2.6, .8, fill=stroke)
        f.rect(-7.6, -4.3, 15.2, 8.6, 1.6, stroke=stroke, fill=fill, width=1.2)
        f.line(2.2, 0, 6.2, 0, stroke=stroke, width=1.2)


def person_top(f, x, y, degrees=180, size=1.0, stroke="ink", fill="body"):
    """Shoulders and head from above. The nose shows where they look."""
    with f.group(x, y, -degrees, size):
        f.path("M-3.2 -8.4C1.6 -9.4 3.4 -6.2 3.2 -3L3.2 3C3.4 6.2 1.6 9.4 -3.2 8.4C-4.8 5 -4.8 -5 -3.2 -8.4Z", stroke=stroke,
               fill=fill, width=1.1)
        f.circle(.4, 0, 3.9, stroke=stroke, fill="paper", width=1.1)
        f.line(4.3, 0, 5.6, 0, stroke=stroke, width=1.4)


# ---------------------------------------------------------------- figure 1: the four steps

STEPS = ("How a shot comes about, in four steps. 1, find the person: the depth camera tracks the body. Hands on the hips "
         "lock on, crossed arms start a shot. 2, look for space: on a map of the room, the robot measures how far it is to "
         "a wall in front, behind, left and right. 3, pick a shot: with more than 2 metres on every side it drives half a "
         "circle around the person, otherwise it follows them. 4, move the base and the arm: the base keeps its distance "
         "and faces the person, and the arm tilts the camera up by 23 degrees.")


def steps(theme):
    f = Figure(theme, 846, 360, STEPS, ACCENT)
    left = (0, 220, 440, 652)
    top = 112
    texts = [("Find the person", ("A depth camera tracks the body.", "Hands on the hips lock on,", "crossed arms start a shot.")),
             ("Look for space", ("How far is it to a wall in front,", "behind, left and right? Four", "rays on the map answer that.")),
             ("Pick a shot", ("Over 2 m free on all four sides:", "half a circle around the person.", "Less than that: follow them.")),
             ("Move base and arm", ("The base keeps the distance", "and faces the person while", "the arm tilts the camera up."))]
    for i, (x, (head, lines)) in enumerate(zip(left, texts)):
        f.text(x, 16, str(i + 1), 17, "bold", "accent")
        f.text(x + 17, 16, head, 17, "bold", "ink")
        f.text(x, 42, lines, 13.5)
        assert max(text_width(line, 13.5) for line in lines) < 200, lines

    # 1: the robot and the person, to scale
    floor, m = top + 141, 68
    robot_x, person_x = 14, 14 + 2 * m + 2

    def at(x, z):
        return robot_x + x * m, floor - z * m

    eye = at(-.03, .40)
    far = person_x + 23
    over = eye[1] - (eye[1] - (floor - 1.78 * m)) * (far - eye[0]) / (person_x - eye[0])
    f.lines([eye, (far, over), (far, floor), (person_x + 8, floor)], close=True, fill="wash")
    f.line(*eye, far, over, stroke="grey", width=.8)
    f.line(*eye, person_x + 8, floor, stroke="grey", width=.8)
    middle = person(f, person_x, floor, m)
    base(f, at, m, .9, detail=False)
    arm(f, at, m, SHOT_START, width=.9)
    f.line(-1, floor + .6, person_x + 24, floor + .6, stroke="ink", width=1.25)
    f.line(*eye, *middle, stroke="accent", width=1.5)
    f.circle(*middle, 3.6, fill="accent")
    y = floor + 13
    f.line(eye[0], y, person_x, y, stroke="grey", width=1)
    for x in (eye[0], person_x):
        f.line(x, y - 4, x, y + 4, stroke="grey", width=1)
    f.text((eye[0] + person_x) / 2, y + 4.4, "2 m", 13, fill="ink", anchor="middle", halo=True)

    # 2: the free space, in the simulated 9 x 9 m room
    m, x0, y0 = 16, left[1] + 13, top + 5
    for i in range(1, 9):
        f.line(x0 + i * m, y0, x0 + i * m, y0 + 9 * m, stroke="hair", width=.8)
        f.line(x0, y0 + i * m, x0 + 9 * m, y0 + i * m, stroke="hair", width=.8)
    f.rect(x0 - 1.5, y0 - 1.5, 9 * m + 3, 9 * m + 3, stroke="ink", width=2.5)
    x, y = x0 + 2.4 * m, y0 + 4.5 * m
    for ex, ey in ((x0 + 9 * m, y), (x0, y), (x, y0), (x, y0 + 9 * m)):
        f.line(x, y, ex, ey, stroke="accent", width=1.5)
        f.circle(ex, ey, 2.6, fill="accent")
    person_top(f, x + 2.1 * m, y)
    robot_top(f, x, y, 0)
    f.text(x0 + 6.9 * m, y - 6, "6.6 m", 13, fill="ink", anchor="middle", halo=True)
    f.text(x0 + 1.12 * m, y - 9, "2.4 m", 13, fill="ink", anchor="middle", halo=True)
    f.text(x + 6, y0 + 1.75 * m, "4.5 m", 13, fill="ink", halo=True)
    f.text(x + 6, y0 + 7.9 * m, "4.5 m", 13, fill="ink", halo=True)

    # 3: the two shots
    m, cx, cy = 20, left[2] + 72, top + 50
    f.circle(cx, cy, 2 * m, stroke="grey", width=1, dash="3 4")
    view(f, *polar(cx, cy, 2 * m, 90), 1.7 * m, 270)
    person_top(f, cx, cy)
    f.path(arc(cx, cy, 2 * m, 172, 14), stroke="accent", width=1.75)
    robot_top(f, *polar(cx, cy, 2 * m, 180), 0, stroke="grey")
    robot_top(f, *polar(cx, cy, 2 * m, 90), 270)
    tip = polar(cx, cy, 2 * m, 8)
    f.arrow([polar(cx, cy, 2 * m, 14), tip], stroke="accent", width=1.75)
    y, wall = top + 128, 1.0 * m
    for side in (-1, 1):
        f.line(left[2] + 12, y + side * wall, left[2] + 150, y + side * wall, stroke="ink", width=2.5)
    x = left[2] + 42
    view(f, x + 5, y, 1.6 * m, 0)
    f.line(left[2] + 14, y, x - 9, y, stroke="accent", width=1.75)
    robot_top(f, x, y, 0)
    person_top(f, x + 2 * m, y, 0)
    f.arrow([(x + 2 * m + 10, y), (x + 2 * m + 40, y)], stroke="grey", dash="3 4")

    # 4: the arm, to scale
    m, floor = 300, top + 141
    origin = left[3] + 43

    def at(x, z):
        return origin + x * m, floor - z * m

    for pose, fill, stroke in ((SHOT_START, "wash", "grey"), (SHOT_END, "pale", "accent")):
        joints, tilt = arm_points(*pose)
        x, y = at(*joints[-1])
        view(f, *polar(x, y, .09 * m, tilt), 54, tilt, 15, fill, stroke, "3 3" if fill == "wash" else None)
    base(f, at, m)
    arm(f, at, m, SHOT_START, "grey", width=1, dash="3 3")
    arm(f, at, m, SHOT_END)
    f.line(left[3], floor + .6, 846, floor + .6, stroke="ink", width=1.25)

    # how the steps connect
    mid = top + 77
    f.arrow([(left[0] + 185, mid), (left[1] + 4, mid)])
    x = left[1] + 13 + 9 * 16 + 10
    f.lines([(x, mid), (x + 16, mid), (x + 16, top + 50), (x + 17, top + 50)], stroke="ink")
    f.arrow([(x + 16, top + 50), (left[2] + 12, top + 50)])
    f.lines([(x + 16, mid), (x + 16, top + 128)], stroke="ink")
    f.arrow([(x + 16, top + 128), (left[2] + 4, top + 128)])
    f.arrow([(left[2] + 160, mid), (left[3] - 8, mid)])

    # what comes in from outside
    y = top + 190
    x = left[0] + 196
    f.arrow([(x, y + 4), (x, mid + 5)])
    f.text(x - 6, y + 22, "Map and position", 13.5, "bold", "ink")
    f.text(x - 6, y + 41, "a map made beforehand, AMCL on the laser scanner", 13.5)
    x = left[2] + 182
    f.arrow([(x, y + 4), (x, mid + 5)])
    f.text(x - 6, y + 22, "Settings", 13.5, "bold", "ink")
    f.text(x - 6, y + 41, "2 m radius, 0.2 m/s, 30 s a shot", 13.5)
    f.save("steps")


# ---------------------------------------------------------------- figure 2: one orbit

def read(name):
    with open(HERE / "data" / name, newline="") as file:
        return list(csv.DictReader(file))


ORBIT = ("One orbit, recorded in the simulator. The robot starts 2.1 metres from the person and drives half a circle around "
         "them in 30 seconds. It stays 2.0 metres away, slides sideways at 0.2 metres per second and always faces the "
         "person. In the first 10 seconds the arm tilts the camera from 4 to 27 degrees above level.")
SPEED_UP, LOOP = 3, 14  # the animation runs 3 times as fast as the robot and starts again every 14 s


def orbit(theme):
    f = Figure(theme, 846, 308, ORBIT, ACCENT)
    rows = [{k: float(v) for k, v in row.items()} for row in read("orbit.csv") if float(row["seconds"]) >= 0]
    end = rows[-2]["seconds"]

    def moment(seconds):
        return min(rows, key=lambda row: abs(row["seconds"] - seconds))

    def animate(still, frames):
        """Moves a group along with the recording. Without animation it stays where `still` puts it."""
        name = f"a{len(f.css)}"
        stops = [f"{100 * t / SPEED_UP / LOOP:.2f}%{{transform:{css}}}" for t, css in frames]
        f.css.append(f"@keyframes {name}{{{''.join(stops)}100%{{transform:{frames[-1][1]}}}}}"
                     f".{name}{{animation:{name} {LOOP}s linear infinite}}"
                     f"@media(prefers-reduced-motion:reduce){{.{name}{{animation:none}}}}")
        return f.group(*still, cls=name)

    # the robot's path from above
    m, x0, y0, wide, high = 48, .5, 4, 7, 5
    cx, cy = x0 + wide / 2 * m, y0 + 3.45 * m
    for i in range(wide + 1):
        f.line(x0 + i * m, y0, x0 + i * m, y0 + high * m, stroke="hair", width=.8)
    for i in range(high + 1):
        f.line(x0, y0 + i * m, x0 + wide * m, y0 + i * m, stroke="hair", width=.8)

    def place(row):
        return cx + row["x"] * m, cy - row["y"] * m

    for seconds in (2, 12, 22):
        x, y = place(moment(seconds))
        view(f, x, y, 1.68 * m, moment(seconds)["heading_deg"], 18, "wash", "hair")
    track = [place(row) for row in rows if 2 <= row["seconds"] <= 32][::5]
    f.lines(track, stroke="accent", width=2)
    for seconds in (2, 12, 22, 32):
        row = moment(seconds)
        x, y = place(row)
        robot_top(f, x, y, row["heading_deg"], stroke="grey")
        lx, ly = polar(x, y, 27, math.degrees(math.atan2(row["y"], row["x"])))
        f.text(lx, ly + 4.5, f"{seconds - 2} s", 13, fill="ink", anchor="middle", halo=True)
    last = moment(32)
    x, y = place(last)
    frames = [(row["seconds"], "translate({:.1f}px,{:.1f}px) rotate({:.1f}deg)".format(*place(row), -row["heading_deg"]))
              for row in rows[::10]]
    with animate((x, y, -last["heading_deg"]), frames):
        view(f, 0, 0, 1.68 * m, 0, 18)
        robot_top(f, 0, 0, 0)
    person_top(f, cx, cy, 180, 1.15)
    f.line(x0 + 2 * m, y0 + 4.5 * m, x0 + 3 * m, y0 + 4.5 * m, stroke="ink", width=1.5)
    f.text(x0 + 2.5 * m, y0 + 4.5 * m - 6, "1 m", 13, fill="ink", anchor="middle", halo=True)

    # what the robot does meanwhile
    left, right = 404, 846 - 52
    scale = (right - left) / end

    def panel(y, height, name, key, low, high, marks, unit):
        f.text(left, y - 10, name, 13.5, "bold", "ink")

        def at(value):
            return y + height * (1 - (value - low) / (high - low))

        for value in marks:
            f.line(left, at(value), right, at(value), stroke="hair", width=.8)
            f.text(right + 7, at(value) + 4.5, f"{value:g}{unit}" if value else "0", 13)
        for seconds in range(2, 33, 10):
            f.line(left + seconds * scale, y, left + seconds * scale, y + height, stroke="hair", width=.8)
        points = []
        for row in rows[:-1]:
            x, v = left + row["seconds"] * scale, at(row[key])
            if points and abs(points[-1][1] - v) > 6:  # a command changes in one step
                points.append((x, points[-1][1]))
            points.append((x, v))
        slim = [p for i, p in enumerate(points) if i in (0, len(points) - 1) or
                not (points[i - 1][1] == p[1] == points[i + 1][1])]
        for i in range(0, len(slim) - 1, 90):
            f.lines(slim[i:i + 91], stroke="accent", width=2)
        dots = [(row["seconds"], f"translate({left + row['seconds'] * scale:.1f}px,{at(row[key]):.1f}px)")
                for i, row in enumerate(rows[:-1]) if i % 5 == 0 or key == "sideways_speed"]
        with animate((left + 32 * scale, at(moment(32 if key != "sideways_speed" else 31.8)[key])), dots):
            f.circle(0, 0, 4.2, fill="accent", stroke="paper", width=1.5)

    panel(24, 48, "Distance to the person", "distance", 1.5, 2.5, (1.5, 2, 2.5), " m")
    panel(110, 40, "Sideways speed", "sideways_speed", 0, .2, (0, .2), " m/s")
    panel(188, 48, "Upward tilt of the camera", "camera_tilt_deg", 0, 30, (0, 15, 30), "°")
    for seconds in range(0, 31, 10):
        f.text(left + (seconds + 2) * scale, 255, f"{seconds} s", 13, anchor="middle")
    f.text(0, 292, "Recorded in the simulator, shown at 3 times the speed. The arm gets ready for 2 s before the shot and "
                   "goes back in 2 s after it.", 13)
    f.save("orbit")


# ---------------------------------------------------------------- figure 3: how the parts connect

SYSTEM = ("How the parts connect. The map and AMCL give the position in the room, body tracking gives the person on "
          "/body_posture, and gestures set /mode. The cinematography node has three threads: the main loop follows the "
          "person, the shot thread drives an orbit or a tracking shot, and the arm thread moves the camera. Speeds go to the "
          "base on /cmd_vel at 20 Hz and joint angles to the arm on /arm_teleop at 30 Hz. The recorder saves the arm "
          "camera's pictures to an .avi file while /mode is 3.")


def system(theme):
    f = Figure(theme, 846, 296, SYSTEM, ACCENT)

    def box(x, y, w, h, name, note=None, own=False):
        f.rect(x, y, w, h, 5, stroke="ink" if own else "grey", fill="paper", width=1.25)
        middle = y + h / 2 + 4.7
        if note:
            f.text(x + w / 2, middle - 8.5, name, 13.5, "bold" if own else "regular", "ink", "middle")
            f.text(x + w / 2, middle + 8.5, note, 13, fill="text", anchor="middle")
        else:
            f.text(x + w / 2, middle, name, 13.5, "bold" if own else "regular", "ink", "middle")

    def signal(points, name, rate=None, at=None):
        f.arrow(points, stroke="ink")
        x, y = at or ((points[0][0] + points[-1][0]) / 2 - 3, points[-1][1] - 7)
        f.text(x, y, name, 13, "italic", "ink", "middle")
        if rate:
            f.text(x, y + 23, rate, 13, "italic", "text", "middle")

    f.text(0, 14, "ROS and the vendor's packages", 13)
    f.rect(400, 0, 250, 286, 8, fill="wash")
    f.text(414, 21, "This repository", 13.5, "bold", "accent")

    rows = (56, 122, 188, 254)
    box(1, rows[0] - 19, 112, 38, "Laser scanner")
    box(1, rows[1] - 19, 112, 38, "Depth camera")
    box(1, rows[3] - 19, 112, 38, "Arm camera")
    box(156, rows[0] - 19, 118, 38, "Map, AMCL")
    box(156, rows[1] - 19, 118, 38, "Body tracking")
    box(156, rows[2] - 19, 118, 38, "Gestures")
    for row in rows[:2]:
        f.arrow([(112, row), (155, row)])
    f.arrow([(215, rows[1] + 19), (215, rows[2] - 20)])

    f.rect(414, 31, 222, 190, 6, stroke="ink", width=1.25)
    box(426, rows[0] - 14, 198, 46, "Main loop", "follows the person", True)
    box(426, rows[1] - 19, 198, 46, "Shot thread", "orbit or tracking shot", True)
    box(426, rows[2] - 24, 198, 46, "Arm thread", "tilts the camera", True)
    box(414, rows[3] - 21, 222, 42, "Recorder", None, True)

    signal([(274, rows[0]), (413, rows[0])], "/map, tf")
    signal([(274, rows[1]), (413, rows[1])], "/body_posture")
    signal([(274, rows[2]), (413, rows[2])], "/mode")
    f.lines([(368, rows[2]), (368, rows[3] - 10)], stroke="ink")
    f.arrow([(368, rows[3] - 10), (413, rows[3] - 10)])
    signal([(112, rows[3] + 8), (413, rows[3] + 8)], "/usb_cam/image_raw", at=(240, rows[3] + 1))

    box(737, rows[0] + 11, 108, 38, "Mecanum base")
    box(737, rows[2] - 20, 108, 38, "Six-axis arm")
    box(737, rows[3] - 19, 108, 38, "Video, .avi")
    join = rows[0] + 30
    f.lines([(624, rows[0] + 9), (662, rows[0] + 9), (662, rows[1] + 4), (624, rows[1] + 4)], stroke="ink")
    signal([(662, join), (737, join)], "/cmd_vel", "20 Hz", at=(697, join - 7))
    signal([(624, rows[2] - 1), (737, rows[2] - 1)], "/arm_teleop", "30 Hz", at=(692, rows[2] - 8))
    f.arrow([(636, rows[3]), (737, rows[3])])
    f.save("system")


if __name__ == "__main__":
    for theme in THEMES:
        steps(theme)
        orbit(theme)
        system(theme)

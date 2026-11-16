import math
import os
import sys
import xml.etree.ElementTree as ET


def _airframe():
    try:
        from imav_arena import airframe
    except ImportError:
        sys.path.insert(
            0,
            os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "..", "sim", "imav_arena"),
        )
        from imav_arena import airframe
    return airframe


DRONE = _airframe().map_box("y")


def arena_dir():
    try:
        from ament_index_python.packages import get_package_share_directory

        return get_package_share_directory("imav_arena")
    except Exception:
        return os.path.join(os.path.dirname(__file__), "../../../../../sim/imav_arena")


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (
        math.cos(r),
        math.sin(r),
        math.cos(p),
        math.sin(p),
        math.cos(y),
        math.sin(y),
    )
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _apply(R, v):
    return tuple(sum(R[i][j] * v[j] for j in range(3)) for i in range(3))


def _compose(Rp, tp, Rc, tc):
    return (
        [
            [sum(Rp[i][k] * Rc[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)
        ],
        tuple(tp[i] + _apply(Rp, tc)[i] for i in range(3)),
    )


def _pose(node):
    p = node.find("pose")
    v = [float(x) for x in p.text.split()] if p is not None and p.text else [0] * 6
    v += [0] * (6 - len(v))
    return _rpy(*v[3:]), tuple(v[:3])


def _primitives(link, R, t):
    out = []
    for col in link.findall("collision"):
        Rc, tc = _compose(R, t, *_pose(col))
        geo = col.find("geometry")
        box, cyl = geo.find("box"), geo.find("cylinder")
        if box is not None:
            out.append(
                (
                    "box",
                    tc,
                    Rc,
                    tuple(float(x) for x in box.find("size").text.split()),
                )
            )
        elif cyl is not None:
            out.append(
                (
                    "cyl",
                    tc,
                    Rc,
                    (float(cyl.find("radius").text), float(cyl.find("length").text)),
                )
            )
    return out


def load_world(arena=None, world_file="arena.sdf"):
    arena = arena or arena_dir()
    world = ET.parse(os.path.join(arena, world_file)).getroot().find("world")
    out = []
    for model in world.findall("model"):
        R, t = _pose(model)
        for link in model.findall("link"):
            Rl, tl = _compose(R, t, *_pose(link))
            out += [(model.get("name"),) + p for p in _primitives(link, Rl, tl)]
    for inc in world.findall("include"):
        uri = inc.find("uri").text.replace("model://", "")
        path = os.path.join(arena, "models", uri, "model.sdf")
        if uri.startswith("hawaii") or not os.path.exists(path):
            continue
        name = inc.find("name").text if inc.find("name") is not None else uri
        Rm, tm = _compose(*_pose(inc), *_pose(ET.parse(path).getroot().find("model")))
        for link in ET.parse(path).getroot().find("model").findall("link"):
            Rl, tl = _compose(Rm, tm, *_pose(link))
            out += [(name,) + p for p in _primitives(link, Rl, tl)]
    return out


def gap(prim, centre, samples=96):
    _, kind, c, R, d = prim
    if kind == "box":
        half = [sum(abs(R[i][j]) * d[j] for j in range(3)) / 2 for i in range(3)]
        sep = [abs(centre[i] - c[i]) - half[i] - DRONE[i] / 2 for i in range(3)]
        return (
            max(sep)
            if max(sep) < 0
            else math.sqrt(sum(s * s for s in sep if s > 0))
        )

    r, L = d
    axis = _apply(R, (0, 0, 1))
    best = 1e9
    for k in range(samples + 1):
        q = [c[i] + axis[i] * (k / samples - 0.5) * L for i in range(3)]
        sep = [abs(q[i] - centre[i]) - DRONE[i] / 2 for i in range(3)]
        best = min(
            best,
            (
                max(sep)
                if max(sep) < 0
                else math.sqrt(sum(v * v for v in sep if v > 0))
            )
            - r,
        )
    return best


def clearances(centre, world):
    out = {}
    for prim in world:
        out[prim[0]] = min(out.get(prim[0], 1e9), gap(prim, centre))
    return out


def worst(centre, world):
    return min((v, k) for k, v in clearances(centre, world).items())

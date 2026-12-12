#!/usr/bin/env python3
"""Turn a ROS map_server occupancy grid (rtabmap-export --map .pgm + .yaml) into a
Gazebo Harmonic world: every occupied cell becomes wall, merged into as few boxes as
possible, all inside one static model. Map coordinates are kept (map frame = world
frame), so the dock at map (0,0) facing +x is world (0,0) yaw 0.

  python3 map_to_gz_world.py MAP.yaml OUT.sdf [--height 1.0] [--min-blob 1]
                             [--world-name stingray_house]
                             [--carve-poses POSES.txt] [--preview OUT.png]

--min-blob N drops occupied blobs (8-connected) smaller than N cells (1 = keep all).
--carve-poses: "path carving". POSES.txt = rtabmap-export --poses output (RGB-D SLAM
  format: stamp x y z qx qy qz qw [id]) of where the REAL robot drove. Any occupied cell
  whose centre lies inside the robot footprint at any pose (interpolated between
  consecutive poses) can't be a permanent obstacle -- a moved door, a person -- and is
  deleted. Footprint = Stormy's Nav2 footprint (base_link frame).
--preview: PNG of the result (4x): black kept walls, red carved by the path, orange
  specks dropped by --min-blob, magenta --erase'd, blue the real path, light grey free,
  mid grey unknown.
--erase X,Y[,R] (repeatable): delete every SMALL blob (<= 20 cells, so never a real wall)
  that has a cell centre within R m (default 0.15) of map point (X, Y). For hand-picked
  bogus clusters, e.g. --erase=-2.14,0.49 (use = when X is negative).
--out-map BASE: also write the cleaned grid as BASE.pgm + BASE.yaml (map_server format,
  same resolution/origin; removed cells become free) -- e.g. for localizer_type:=map_server_tf.
--walls smooth [--smooth-eps M]: instead of one box per run of cells, trace the outline of
  each wall region (holes included) along the cell edges, simplify it (Douglas-Peucker,
  tolerance M m, default 0.035) so diagonal staircases become straight walls, and write
  the extruded outlines as one mesh OUT_walls.obj next to OUT.sdf (sides + top caps,
  referenced by a relative uri). Outlines are checked to be simple (no self/hole
  crossings); a region that can't be made valid falls back to boxes. (SDF <polyline> was
  tried first: Gazebo's own triangulation fails on the large wall outline.)
  --preview then also draws the smooth outlines in green.
"""
import argparse
import os
import sys

import cv2
import numpy as np
import yaml
from PIL import Image
from scipy import ndimage


def load_map(yaml_path):
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img_path = meta['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_path)
    img = np.array(Image.open(img_path).convert('L'), dtype=np.float64)
    # map_server semantics: p = (255 - v) / 255 (negate 0); occupied if p > occupied_thresh
    p = img / 255.0 if meta.get('negate', 0) else (255.0 - img) / 255.0
    occ = p > meta.get('occupied_thresh', 0.65)
    free = p < meta.get('free_thresh', 0.196)
    ox, oy, oyaw = meta['origin']
    if abs(oyaw) > 1e-9:
        sys.exit('map origin yaw != 0 is not supported')
    return occ, free, float(meta['resolution']), float(ox), float(oy)


# Stormy's Nav2 footprint (robots/stingray/config/nav2_params.yaml), base_link frame
FOOTPRINT = np.array([[0.123, 0.06], [0.06, 0.145], [-0.065, 0.145], [-0.278, 0.035],
                      [-0.278, 0.015], [-0.237, -0.03], [-0.065, -0.145], [0.06, -0.145],
                      [0.123, -0.06]])


def inside(px, py, poly):
    """Vectorised even-odd point-in-polygon."""
    ins = np.zeros(px.shape, bool)
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        ins ^= ((yi > py) != (yj > py)) & (px < (xj - xi) * (py - yi) / (yj - yi + 1e-12) + xi)
        j = i
    return ins


def load_path(poses_txt, step=0.05, dyaw=np.radians(5), max_gap_m=1.0, max_gap_s=5.0):
    """Real robot poses (x, y, yaw), time-sorted, interpolated between close neighbours."""
    P = np.loadtxt(poses_txt, comments='#', ndmin=2)
    P = P[np.argsort(P[:, 0])]
    t, x, y = P[:, 0], P[:, 1], P[:, 2]
    yaw = 2 * np.arctan2(P[:, 6], P[:, 7])
    out = [(x[0], y[0], yaw[0])]
    for k in range(1, len(P)):
        d = np.hypot(x[k] - x[k - 1], y[k] - y[k - 1])
        dy = np.angle(np.exp(1j * (yaw[k] - yaw[k - 1])))
        n = 1
        if d < max_gap_m and t[k] - t[k - 1] < max_gap_s:
            n = max(1, int(np.ceil(max(d / step, abs(dy) / dyaw))))
        for s in np.arange(1, n + 1) / n:
            out.append((x[k - 1] + s * (x[k] - x[k - 1]), y[k - 1] + s * (y[k] - y[k - 1]),
                        yaw[k - 1] + s * dy))
    return np.array(out), len(P)


def carve(occ, res, ox, oy, path):
    """Mask of occupied cells inside the footprint at any path pose."""
    h, _ = occ.shape
    r, c = np.nonzero(occ)
    cx = ox + (c + 0.5) * res
    cy = oy + (h - r - 0.5) * res
    hit = np.zeros(len(r), bool)
    for x, y, yaw in path:
        dx, dy = cx - x, cy - y
        near = dx * dx + dy * dy < 0.31 ** 2   # footprint fits in a 0.31 m circle
        if not near.any():
            continue
        cs, sn = np.cos(yaw), np.sin(yaw)
        lx = cs * dx[near] + sn * dy[near]
        ly = -sn * dx[near] + cs * dy[near]
        hit[np.flatnonzero(near)[inside(lx, ly, FOOTPRINT)]] = True
    mask = np.zeros_like(occ)
    mask[r[hit], c[hit]] = True
    return mask


def preview(png, occ_kept, carved, specks, erased, free, res, ox, oy, path, scale=4, comps=()):
    h, w = occ_kept.shape
    img = np.full((h, w, 3), 150, np.uint8)           # unknown
    img[free] = (235, 235, 235)
    if path is not None:
        cols = ((path[:, 0] - ox) / res).astype(int)
        rows = h - 1 - ((path[:, 1] - oy) / res).astype(int)
        ok = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
        img[rows[ok], cols[ok]] = (60, 120, 255)      # real path
    img[occ_kept] = (0, 0, 0)
    img[specks] = (255, 150, 0)
    img[carved] = (230, 0, 0)
    img[erased] = (230, 0, 230)
    big = np.array(Image.fromarray(img).resize((w * scale, h * scale), Image.NEAREST))
    for comp in comps:                                # smooth outlines, same pixel grid
        cv2.polylines(big, [p.reshape(-1, 1, 2).astype(np.int32) for p in comp], True,
                      (0, 190, 0), 1)
    Image.fromarray(big).save(png)


def merge_rects(occ):
    """Greedy: horizontal runs per row, extended downward while the next row has the
    identical run. Returns [x0, x1, r0, r1] inclusive, in image rows (row 0 = top)."""
    rects, active = [], {}
    for r in range(occ.shape[0]):
        row = np.concatenate(([0], occ[r].astype(np.int8), [0]))
        d = np.diff(row)
        runs = zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1) - 1)
        nxt = {}
        for x0, x1 in runs:
            key = (int(x0), int(x1))
            rect = active.pop(key, None)
            if rect is None:
                rect = [key[0], key[1], r, r]
            rect[3] = r
            nxt[key] = rect
        rects.extend(active.values())
        active = nxt
    rects.extend(active.values())
    return rects


def _crossings(a, b, skip_adjacent=False, chunk=256):
    """True if any segment of closed polygon a touches/crosses any segment of closed
    polygon b (int pixel coords; exact arithmetic). skip_adjacent: a is b, ignore
    neighbouring segments that share a vertex."""
    a0, a1 = a, np.roll(a, -1, axis=0)
    b0, b1 = b, np.roll(b, -1, axis=0)
    n = len(a)

    def orient(p, q, r):
        return np.sign((q[..., 0] - p[..., 0]) * (r[..., 1] - p[..., 1])
                       - (q[..., 1] - p[..., 1]) * (r[..., 0] - p[..., 0]))

    for s in range(0, n, chunk):
        A0, A1 = a0[s:s + chunk, None, :], a1[s:s + chunk, None, :]
        B0, B1 = b0[None], b1[None]
        hit = ((orient(A0, A1, B0) * orient(A0, A1, B1) <= 0)
               & (orient(B0, B1, A0) * orient(B0, B1, A1) <= 0)
               & (np.minimum(A0[..., 0], A1[..., 0]) <= np.maximum(B0[..., 0], B1[..., 0]))
               & (np.minimum(B0[..., 0], B1[..., 0]) <= np.maximum(A0[..., 0], A1[..., 0]))
               & (np.minimum(A0[..., 1], A1[..., 1]) <= np.maximum(B0[..., 1], B1[..., 1]))
               & (np.minimum(B0[..., 1], B1[..., 1]) <= np.maximum(A0[..., 1], A1[..., 1])))
        if skip_adjacent:
            i = np.arange(s, min(s + chunk, n))[:, None]
            j = np.arange(len(b))[None, :]
            d = np.abs(i - j)
            hit &= ~((d <= 1) | (d == n - 1))
        if hit.any():
            return True
    return False


def _valid_component(outer, holes):
    """Closed, simple outer + simple holes strictly inside it, nothing touching."""
    polys = [outer] + holes
    if any(len(p) < 3 for p in polys):
        return False
    if any(_crossings(p, p, skip_adjacent=True) for p in polys):
        return False
    for k, hp in enumerate(holes):
        if cv2.pointPolygonTest(outer.reshape(-1, 1, 2).astype(np.int32),
                                (float(hp[0][0]), float(hp[0][1])), False) <= 0:
            return False
        if _crossings(outer, hp) or any(_crossings(hp, q) for q in holes[k + 1:]):
            return False
    return True


def smooth_walls(occ, forbid, eps_m, res, s=4):
    """Trace + simplify wall outlines. Returns (components, fallback_cells, up, closed):
    components = [[outer, hole, ...], ...] as int arrays in s-times upsampled pixel coords
    (boundary-pixel centres, i.e. ~0.5 px inside the cell edges); fallback_cells = cells of
    regions that could not be made valid (emit those as boxes)."""
    closed = cv2.morphologyEx(occ.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)) > 0
    closed &= ~forbid            # never re-grow carved / erased cells
    closed |= occ
    lab, _ = ndimage.label(closed, structure=np.ones((3, 3), bool))
    up = np.kron(closed, np.ones((s, s), bool)).astype(np.uint8)
    cnts, hier = cv2.findContours(np.pad(up, 1), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    cnts = [c[:, 0, :] - 1 for c in cnts]                  # undo the pad
    hier = hier[0] if hier is not None else []
    comps, fallback = [], np.zeros_like(closed)
    e0 = eps_m / res * s
    for i, (nxt, prv, child, parent) in enumerate(hier):
        if parent != -1:
            continue
        hole_ids = []
        while child != -1:
            if cv2.contourArea(cnts[child].reshape(-1, 1, 2)) >= s * s:   # >= 1 cell
                hole_ids.append(child)
            child = hier[child][0]
        for e in (e0, e0 / 2, e0 / 4):
            ap = [cv2.approxPolyDP(cnts[k].reshape(-1, 1, 2), e, True)[:, 0, :]
                  for k in [i] + hole_ids]
            if _valid_component(ap[0], ap[1:]):
                comps.append(ap)
                break
        else:
            u, v = cnts[i][0]
            fallback |= lab == lab[v // s, u // s]
    return comps, fallback, up, closed


SDF_HEAD = """<?xml version="1.0" ?>
<!-- Generated by map_to_gz_world.py from {src} ({w}x{h} cells, {res} m/cell).
     {nocc} occupied cells -> {desc}, {height} m tall. World frame = map frame:
     +x East, +y North, dock at (0,0) facing +x. Spawn Stormy at x=0 y=0 yaw=0. -->
<sdf version='1.10'>
  <world name='{world}'>
    <physics name='4ms' type='ode'>
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <plugin name='gz::sim::systems::Physics' filename='gz-sim-physics-system'/>
    <plugin name='gz::sim::systems::UserCommands' filename='gz-sim-user-commands-system'/>
    <plugin name='gz::sim::systems::SceneBroadcaster' filename='gz-sim-scene-broadcaster-system'/>
    <plugin name='gz::sim::systems::Contact' filename='gz-sim-contact-system'/>
    <plugin name='gz::sim::systems::Imu' filename='gz-sim-imu-system'/>
    <plugin name='gz::sim::systems::Magnetometer' filename='gz-sim-magnetometer-system'/>
    <plugin name='gz::sim::systems::AirPressure' filename='gz-sim-air-pressure-system'/>
    <plugin name='gz::sim::systems::NavSat' filename='gz-sim-navsat-system'/>
    <plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'>
      <render_engine>ogre2</render_engine>
    </plugin>

    <gravity>0 0 -9.8</gravity>
    <atmosphere type='adiabatic'/>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.8 0.85 0.9 1</background>
      <shadows>false</shadows>
    </scene>

    <light type='directional' name='sun'>
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <model name='ground_plane'>
      <static>true</static>
      <link name='link'>
        <collision name='collision'>
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
        <visual name='visual'>
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material>
            <ambient>0.55 0.5 0.45 1</ambient>
            <diffuse>0.55 0.5 0.45 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <model name='house_walls'>
      <static>true</static>
      <link name='walls'>
"""

BOX = """        <collision name='c{i}'>
          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        </collision>
        <visual name='v{i}'>
          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material>
            <ambient>0.85 0.82 0.75 1</ambient>
            <diffuse>0.85 0.82 0.75 1</diffuse>
          </material>
        </visual>
"""

SDF_TAIL = """      </link>
    </model>
  </world>
</sdf>
"""

WALL_MATERIAL = """          <material>
            <ambient>0.85 0.82 0.75 1</ambient>
            <diffuse>0.85 0.82 0.75 1</diffuse>
          </material>
"""

MESH = """        <collision name='smooth_walls'>
          <geometry><mesh><uri>{uri}</uri></mesh></geometry>
        </collision>
        <visual name='smooth_walls_visual'>
          <geometry><mesh><uri>{uri}</uri></mesh></geometry>
{material}        </visual>
"""


def to_world(comp, ox, oy, res, h, s):
    """Upsampled pixel outlines -> world metres; outer CCW, holes CW."""
    out = []
    for k, p in enumerate(comp):
        q = np.column_stack((ox + (p[:, 0] + 0.5) / s * res, oy + (h - (p[:, 1] + 0.5) / s) * res))
        area = 0.5 * np.sum(q[:, 0] * np.roll(q[:, 1], -1) - np.roll(q[:, 0], -1) * q[:, 1])
        if (area < 0) == (k == 0):
            q = q[::-1]
        out.append(q)
    return out


def cap_triangles(polys):
    """Even-odd fill of non-crossing closed polygons by horizontal slabs: between each pair
    of consecutive vertex heights, sort the edges spanning the slab by x and fill between
    pairs (each trapezoid = 2 CCW triangles). Returns (n, 3, 2)."""
    e0 = np.concatenate([p for p in polys])
    e1 = np.concatenate([np.roll(p, -1, axis=0) for p in polys])
    keep = e0[:, 1] != e1[:, 1]                        # horizontal edges never span a slab
    e0, e1 = e0[keep], e1[keep]
    ylo, yhi = np.minimum(e0[:, 1], e1[:, 1]), np.maximum(e0[:, 1], e1[:, 1])
    ys = np.unique(np.concatenate([p[:, 1] for p in polys]))
    tris = []
    for y0, y1 in zip(ys[:-1], ys[1:]):
        sel = (ylo <= y0) & (yhi >= y1)
        if not sel.any():
            continue
        a, b = e0[sel], e1[sel]
        xat = lambda y: a[:, 0] + (y - a[:, 1]) * (b[:, 0] - a[:, 0]) / (b[:, 1] - a[:, 1])
        x0, x1, xm = xat(y0), xat(y1), xat((y0 + y1) / 2)
        o = np.argsort(xm)
        x0, x1 = x0[o], x1[o]
        for L, R in zip(range(0, len(o) - 1, 2), range(1, len(o), 2)):
            if x0[R] > x0[L]:
                tris.append(((x0[L], y0), (x0[R], y0), (x1[R], y1)))
            if x1[R] > x1[L]:
                tris.append(((x0[L], y0), (x1[R], y1), (x1[L], y1)))
    return np.array(tris)


def write_wall_mesh(obj_path, polys, height):
    """OBJ: vertical sides (outward normals) + top caps. Returns (triangles, cap area)."""
    V, N, F = [], [], []

    def tri(p, q, r, n):
        i = len(V)
        V.extend([p, q, r])
        N.append(n)
        F.append((i + 1, i + 2, i + 3, len(N)))

    for p in polys:
        for a, b in zip(p, np.roll(p, -1, axis=0)):
            d = b - a
            L = np.hypot(*d)
            if L == 0:
                continue
            n = (d[1] / L, -d[0] / L, 0.0)             # outward: right of a->b
            a0, b0 = (a[0], a[1], 0.0), (b[0], b[1], 0.0)
            a1, b1 = (a[0], a[1], height), (b[0], b[1], height)
            tri(a0, b0, b1, n)
            tri(a0, b1, a1, n)
    caps = cap_triangles(polys)
    for t in caps:
        tri(*[(x, y, height) for x, y in t], (0.0, 0.0, 1.0))
    with open(obj_path, 'w') as f:
        f.write('# smooth house walls from map_to_gz_world.py (world coords, metres)\n')
        f.writelines(f'v {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in V)
        f.writelines(f'vn {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in N)
        f.writelines(f'f {a}//{n} {b}//{n} {c}//{n}\n' for a, b, c, n in F)
    cap_area = 0.5 * np.abs(np.cross(caps[:, 1] - caps[:, 0], caps[:, 2] - caps[:, 0])).sum()
    return len(F), cap_area


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map_yaml')
    ap.add_argument('out_sdf')
    ap.add_argument('--height', type=float, default=1.0, help='wall height, m (default 1.0)')
    ap.add_argument('--min-blob', type=int, default=1,
                    help='drop occupied blobs smaller than N cells (default 1 = keep all)')
    ap.add_argument('--world-name', default='stingray_house')
    ap.add_argument('--carve-poses', help='rtabmap-export --poses file of the real robot path')
    ap.add_argument('--preview', help='write a 4x PNG of kept/carved/dropped cells')
    ap.add_argument('--erase', action='append', default=[], metavar='X,Y[,R]',
                    help='delete small blobs (<= 20 cells) within R m (0.15) of (X, Y); repeatable')
    ap.add_argument('--out-map', metavar='BASE', help='write cleaned BASE.pgm + BASE.yaml')
    ap.add_argument('--walls', choices=['boxes', 'smooth'], default='boxes',
                    help='boxes (default) or smooth simplified polyline outlines')
    ap.add_argument('--smooth-eps', type=float, default=0.035, metavar='M',
                    help='outline simplification tolerance, m (default 0.035)')
    a = ap.parse_args()

    occ, free, res, ox, oy = load_map(a.map_yaml)
    h, w = occ.shape
    n_raw = int(occ.sum())

    carved = np.zeros_like(occ)
    path = None
    if a.carve_poses:
        path, n_poses = load_path(a.carve_poses)
        carved = carve(occ, res, ox, oy, path)
        occ = occ & ~carved
        lab_c, n_c = ndimage.label(carved, structure=np.ones((3, 3), bool))
        print(f'path carving: {n_poses} poses -> {len(path)} interpolated; '
              f'deleted {int(carved.sum())} cells in {n_c} spots')

    lab, n = ndimage.label(occ, structure=np.ones((3, 3), bool))
    sizes = np.bincount(lab.ravel())
    specks = np.zeros_like(occ)
    if a.min_blob > 1:
        keep = sizes >= a.min_blob
        keep[0] = True
        specks = occ & ~keep[lab]
        occ = occ & keep[lab]
    print(f'map {w}x{h} @ {res} m, origin ({ox}, {oy}); occupied {n_raw} cells; after carving '
          f'{n} blobs ({int((sizes[1:] == 1).sum())} single-cell); specks dropped '
          f'{int(specks.sum())}; kept {int(occ.sum())}')

    erased = np.zeros_like(occ)
    if a.erase:
        lab, n = ndimage.label(occ, structure=np.ones((3, 3), bool))
        sizes = np.bincount(lab.ravel())
        cx = ox + (np.arange(w) + 0.5) * res
        cy = oy + (h - np.arange(h) - 0.5) * res
        for spec in a.erase:
            v = [float(s) for s in spec.split(',')]
            ex, ey, er = v[0], v[1], (v[2] if len(v) > 2 else 0.15)
            hit = occ & ((cx[None, :] - ex) ** 2 + (cy[:, None] - ey) ** 2 <= er ** 2)
            ids = [i for i in np.unique(lab[hit]) if i and sizes[i] <= 20]
            big = [int(sizes[i]) for i in np.unique(lab[hit]) if i and sizes[i] > 20]
            for i in ids:
                erased |= lab == i
            print(f'erase ({ex}, {ey}, r {er}): removed {len(ids)} blob(s), '
                  f'{int(sum(sizes[i] for i in ids))} cells'
                  + (f'; SKIPPED big blob(s) of {big} cells (real wall?)' if big else ''))
        occ = occ & ~erased

    S = 4                                    # upsampling for outlines == preview scale
    comps, box_cells = [], occ
    if a.walls == 'smooth':
        comps, box_cells, up, closed = smooth_walls(occ, carved | erased, a.smooth_eps, res, S)
        fill = np.zeros_like(up)
        for comp in comps:
            cv2.fillPoly(fill, [p.reshape(-1, 1, 2).astype(np.int32) for p in comp], 1)
        ref = up.astype(bool) & ~np.kron(box_cells, np.ones((S, S), bool))
        px = (res / S) ** 2
        added, lost = int((fill.astype(bool) & ~ref).sum()), int((ref & ~fill.astype(bool)).sum())
        print(f'smooth walls (eps {a.smooth_eps} m): {len(comps)} outlined regions, '
              f'{sum(len(p) for c in comps for p in c)} vertices, '
              f'{sum(len(c) - 1 for c in comps)} holes; closing added '
              f'{int((closed & ~occ).sum())} gap cells; vs cells: +{added * px:.3f} / '
              f'-{lost * px:.3f} m^2 of {ref.sum() * px:.3f} m^2; '
              f'{int(box_cells.sum())} cells left as boxes')

    if a.preview:
        preview(a.preview, occ, carved, specks, erased, free, res, ox, oy, path, S, comps)
        print(f'wrote preview {a.preview}')

    if a.out_map:
        grid = np.full((h, w), 205, np.uint8)            # unknown
        grid[free | carved | specks | erased] = 254       # free (removed cells become floor)
        grid[occ] = 0                                     # kept walls
        Image.fromarray(grid).save(a.out_map + '.pgm')
        with open(a.out_map + '.yaml', 'w') as f:
            f.write(f'image: {os.path.basename(a.out_map)}.pgm\nresolution: {res}\n'
                    f'origin: [{ox}, {oy}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\n'
                    f'free_thresh: 0.196\n')
        print(f'wrote cleaned map {a.out_map}.pgm/.yaml')

    # spawn check: occupied cells within 0.30 m of the dock (0,0)
    cols = (np.arange(w) + 0.5) * res + ox
    rows_y = (h - np.arange(h) - 0.5) * res + oy
    near = occ & ((cols[None, :] ** 2 + rows_y[:, None] ** 2) < 0.30 ** 2)
    print(f'occupied cells within 0.30 m of the dock (0,0): {int(near.sum())}')

    rects = merge_rects(box_cells)
    z = a.height / 2
    desc = f'{len(rects)} boxes'
    mesh_xml = ''
    if a.walls == 'smooth':
        polys = [q for comp in comps for q in to_world(comp, ox, oy, res, h, S)]
        obj = os.path.splitext(a.out_sdf)[0] + '_walls.obj'
        ntri, cap_area = write_wall_mesh(obj, polys, a.height)
        poly_area = sum(abs(0.5 * np.sum(q[:, 0] * np.roll(q[:, 1], -1) - np.roll(q[:, 0], -1) * q[:, 1]))
                        * (1 if i == 0 else -1) for comp in comps
                        for i, q in enumerate(to_world(comp, ox, oy, res, h, S)))
        print(f'wall mesh {obj}: {ntri} triangles; top area {cap_area:.4f} m^2 vs outline '
              f'area {poly_area:.4f} m^2 ({"OK" if abs(cap_area - poly_area) < 1e-6 * max(1, poly_area) else "MISMATCH"})')
        mesh_xml = MESH.format(uri=os.path.basename(obj), material=WALL_MATERIAL)
        desc = f'{len(comps)} smooth regions in {os.path.basename(obj)} ({ntri} triangles) + {len(rects)} boxes'
    parts = [SDF_HEAD.format(src=os.path.basename(a.map_yaml), w=w, h=h, res=res,
                             nocc=int(occ.sum()), desc=desc, height=a.height,
                             world=a.world_name), mesh_xml]
    for i, (x0, x1, r0, r1) in enumerate(rects):
        parts.append(BOX.format(i=i,
                                x=ox + (x0 + x1 + 1) / 2 * res,
                                y=oy + (h - (r0 + r1 + 1) / 2) * res,
                                z=z,
                                sx=(x1 - x0 + 1) * res, sy=(r1 - r0 + 1) * res, sz=a.height))
    parts.append(SDF_TAIL)
    with open(a.out_sdf, 'w') as f:
        f.write(''.join(parts))
    print(f'wrote {a.out_sdf}: {desc}, {a.height} m tall')


if __name__ == '__main__':
    main()

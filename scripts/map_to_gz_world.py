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
"""
import argparse
import os
import sys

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


def preview(png, occ_kept, carved, specks, erased, free, res, ox, oy, path, scale=4):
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
    Image.fromarray(img).resize((w * scale, h * scale), Image.NEAREST).save(png)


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


SDF_HEAD = """<?xml version="1.0" ?>
<!-- Generated by map_to_gz_world.py from {src} ({w}x{h} cells, {res} m/cell).
     {nocc} occupied cells -> {nbox} boxes, {height} m tall. World frame = map frame:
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

    if a.preview:
        preview(a.preview, occ, carved, specks, erased, free, res, ox, oy, path)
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

    rects = merge_rects(occ)
    z = a.height / 2
    parts = [SDF_HEAD.format(src=os.path.basename(a.map_yaml), w=w, h=h, res=res,
                             nocc=int(occ.sum()), nbox=len(rects), height=a.height,
                             world=a.world_name)]
    for i, (x0, x1, r0, r1) in enumerate(rects):
        parts.append(BOX.format(i=i,
                                x=ox + (x0 + x1 + 1) / 2 * res,
                                y=oy + (h - (r0 + r1 + 1) / 2) * res,
                                z=z,
                                sx=(x1 - x0 + 1) * res, sy=(r1 - r0 + 1) * res, sz=a.height))
    parts.append(SDF_TAIL)
    with open(a.out_sdf, 'w') as f:
        f.write(''.join(parts))
    print(f'wrote {a.out_sdf}: {len(rects)} boxes, {a.height} m tall')


if __name__ == '__main__':
    main()

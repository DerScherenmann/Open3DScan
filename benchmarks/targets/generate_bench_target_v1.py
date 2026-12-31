#!/usr/bin/env python3
"""Generate the watertight Open3DScan Tier-3 triangle benchmark target (bench-target-v1).

Produces:
  - benchmarks/targets/bench-target-v1.stl   (binary STL, mm, 100% manifold/watertight)
  - benchmarks/targets/bench-target-v1.json  (marker pocket coordinates + 7-pose guided path)

Geometry:
  - Compact scalene truncated triangular pyramid (50 x 43 x 18 mm, ~13 cm^3, ~15-20 min print).
  - Smooth rounded corners (3.5 mm corner fillets), smooth 4-ring top shoulder fillet,
    and 0.5 mm 45-deg anti-elephant-foot bottom chamfer (zero overhangs, zero supports).
  - 9 smooth 72-segment beveled circular marker pockets (6.4 mm flat seat x 0.5 mm deep)
    on the 4 flat faces (3 top + 2 per sloped side), strictly asymmetric for unique 6-DoF PnP.
"""

import hashlib
import json
import math
import struct
from pathlib import Path

# ---------------------------------------------------------------------------
# Vector helpers
# ---------------------------------------------------------------------------

def v_add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])

def v_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])

def v_scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)

def v_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

def v_cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )

def v_len(a):
    return math.sqrt(v_dot(a, a))

def v_norm(a):
    l = v_len(a)
    if l < 1e-12:
        raise ValueError("Zero-length vector")
    return (a[0] / l, a[1] / l, a[2] / l)

def v_dist(a, b):
    return v_len(v_sub(a, b))

def round3(v):
    return [round(float(c), 3) for c in v]

# ---------------------------------------------------------------------------
# 2D polygon-with-holes triangulation (ear clipping + bridge merging)
# ---------------------------------------------------------------------------

def cross2(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

def poly_area2(pts):
    s = 0.0
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return 0.5 * s

def point_in_tri2(p, a, b, c):
    eps = 1e-9
    return cross2(a, b, p) >= -eps and cross2(b, c, p) >= -eps and cross2(c, a, p) >= -eps

def seg_intersects_strict(a, b, c, d):
    eps = 1e-9
    d1 = cross2(c, d, a)
    d2 = cross2(c, d, b)
    d3 = cross2(a, b, c)
    d4 = cross2(a, b, d)
    return ((d1 > eps and d2 < -eps) or (d1 < -eps and d2 > eps)) and (
        (d3 > eps and d4 < -eps) or (d3 < -eps and d4 > eps)
    )

def point_to_segment_dist2(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
    return math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy))

def merge_holes_into_outer(outer_idx, holes_idx, coords2d):
    poly = list(outer_idx)
    ordered_holes = sorted(
        holes_idx,
        key=lambda h: max(coords2d[i][0] for i in h),
        reverse=True,
    )
    for hole in ordered_holes:
        m_pos = max(range(len(hole)), key=lambda k: coords2d[hole[k]][0])
        m_idx = hole[m_pos]
        m_pt = coords2d[m_idx]

        candidates = sorted(
            range(len(poly)),
            key=lambda p_i: (
                0 if coords2d[poly[p_i]][0] >= m_pt[0] - 1e-9 else 1,
                (coords2d[poly[p_i]][0] - m_pt[0]) ** 2 + (coords2d[poly[p_i]][1] - m_pt[1]) ** 2,
            ),
        )
        chosen = None
        for p_i in candidates:
            v_idx = poly[p_i]
            v_pt = coords2d[v_idx]
            if v_idx == m_idx:
                continue
            blocked = False
            n_p = len(poly)
            for j in range(n_p):
                e0, e1 = poly[j], poly[(j + 1) % n_p]
                if e0 in (m_idx, v_idx) or e1 in (m_idx, v_idx):
                    continue
                if seg_intersects_strict(m_pt, v_pt, coords2d[e0], coords2d[e1]):
                    blocked = True
                    break
            if blocked:
                continue
            for h in ordered_holes:
                n_h = len(h)
                for j in range(n_h):
                    e0, e1 = h[j], h[(j + 1) % n_h]
                    if e0 in (m_idx, v_idx) or e1 in (m_idx, v_idx):
                        continue
                    if seg_intersects_strict(m_pt, v_pt, coords2d[e0], coords2d[e1]):
                        blocked = True
                        break
                if blocked:
                    break
            if not blocked:
                chosen = p_i
                break
        if chosen is None:
            raise RuntimeError("Failed to find visible bridge vertex for hole")

        rotated_hole = hole[m_pos:] + hole[:m_pos]
        poly = (
            poly[: chosen + 1]
            + rotated_hole
            + [m_idx, poly[chosen]]
            + poly[chosen + 1 :]
        )
    return poly

def ear_clip(poly_idx, coords2d):
    verts = list(poly_idx)
    tris = []
    guard = 0
    max_steps = len(verts) * len(verts) + 200
    while len(verts) > 3:
        guard += 1
        if guard > max_steps:
            raise RuntimeError(f"Ear clipping stalled with {len(verts)} vertices remaining")
        n = len(verts)
        clipped = False
        for i in range(n):
            prev_i = verts[(i - 1) % n]
            curr_i = verts[i]
            next_i = verts[(i + 1) % n]
            a, b, c = coords2d[prev_i], coords2d[curr_i], coords2d[next_i]
            if prev_i == next_i:
                verts.pop(i)
                clipped = True
                break
            if cross2(a, b, c) <= 1e-10:
                continue
            inside = False
            for j in range(n):
                cand = verts[j]
                if cand in (prev_i, curr_i, next_i):
                    continue
                p = coords2d[cand]
                if (
                    abs(p[0] - a[0]) < 1e-9 and abs(p[1] - a[1]) < 1e-9
                    or abs(p[0] - b[0]) < 1e-9 and abs(p[1] - b[1]) < 1e-9
                    or abs(p[0] - c[0]) < 1e-9 and abs(p[1] - c[1]) < 1e-9
                ):
                    continue
                if point_in_tri2(p, a, b, c):
                    inside = True
                    break
            if not inside:
                tris.append((prev_i, curr_i, next_i))
                verts.pop(i)
                clipped = True
                break
        if not clipped:
            raise RuntimeError(f"No valid ear found ({len(verts)} vertices remaining)")
    if len(verts) == 3:
        a, b, c = verts
        if len({a, b, c}) == 3 and cross2(coords2d[a], coords2d[b], coords2d[c]) > 1e-10:
            tris.append((a, b, c))
    return tris

# ---------------------------------------------------------------------------
# Rounded 2D triangle helper
# ---------------------------------------------------------------------------

def rounded_triangle_2d(corners, fillet_r, arc_segs=10):
    """Return 3 corner arcs (each a list of `arc_segs + 1` (x, y) points, CCW).

    Straight side `i` connects `arcs[i][-1]` to `arcs[(i + 1) % 3][0]`.
    """
    arcs = []
    for i in range(3):
        p_prev = corners[(i - 1) % 3]
        p_curr = corners[i]
        p_next = corners[(i + 1) % 3]

        d1x, d1y = p_prev[0] - p_curr[0], p_prev[1] - p_curr[1]
        d2x, d2y = p_next[0] - p_curr[0], p_next[1] - p_curr[1]
        l1 = math.hypot(d1x, d1y)
        l2 = math.hypot(d2x, d2y)
        u1 = (d1x / l1, d1y / l1)
        u2 = (d2x / l2, d2y / l2)

        # Interior angle at p_curr
        cos_a = max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1]))
        half_a = 0.5 * math.acos(cos_a)
        tan_dist = fillet_r / math.tan(half_a)
        center_dist = fillet_r / math.sin(half_a)

        bx, by = u1[0] + u2[0], u1[1] + u2[1]
        bl = math.hypot(bx, by)
        bisector = (bx / bl, by / bl)
        center = (p_curr[0] + bisector[0] * center_dist, p_curr[1] + bisector[1] * center_dist)

        t_start = (p_curr[0] + u1[0] * tan_dist, p_curr[1] + u1[1] * tan_dist)
        t_end = (p_curr[0] + u2[0] * tan_dist, p_curr[1] + u2[1] * tan_dist)

        a0 = math.atan2(t_start[1] - center[1], t_start[0] - center[0])
        a1 = math.atan2(t_end[1] - center[1], t_end[0] - center[0])
        # Walk CCW from t_start to t_end
        da = a1 - a0
        while da <= 0.0:
            da += 2.0 * math.pi
        if da > math.pi:
            da -= 2.0 * math.pi

        arc = []
        for s in range(arc_segs + 1):
            ang = a0 + da * (s / arc_segs)
            arc.append((center[0] + fillet_r * math.cos(ang), center[1] + fillet_r * math.sin(ang)))
        arcs.append(arc)
    return arcs

def flatten_arcs(arcs, z):
    return [(x, y, z) for arc in arcs for (x, y) in arc]

# ---------------------------------------------------------------------------
# Mesh builder with shared vertex welding
# ---------------------------------------------------------------------------

class MeshBuilder:
    def __init__(self):
        self.verts = []
        self.vert_map = {}
        self.tris = []

    def add_vert(self, p):
        key = (round(p[0], 6), round(p[1], 6), round(p[2], 6))
        idx = self.vert_map.get(key)
        if idx is None:
            idx = len(self.verts)
            self.verts.append((float(p[0]), float(p[1]), float(p[2])))
            self.vert_map[key] = idx
        return idx

    def add_tri(self, i0, i1, i2):
        if i0 != i1 and i1 != i2 and i2 != i0:
            self.tris.append((i0, i1, i2))

    def stitch_rings(self, lower_ring_3d, upper_ring_3d):
        """Stitch two CCW closed rings of equal length with outward normals."""
        n = len(lower_ring_3d)
        assert len(upper_ring_3d) == n
        lo = [self.add_vert(p) for p in lower_ring_3d]
        hi = [self.add_vert(p) for p in upper_ring_3d]
        for k in range(n):
            kn = (k + 1) % n
            self.add_tri(lo[k], lo[kn], hi[kn])
            self.add_tri(lo[k], hi[kn], hi[k])

    def stitch_strip(self, lower_arc_3d, upper_arc_3d):
        """Stitch two open CCW arcs of equal length with outward normals."""
        n = len(lower_arc_3d)
        assert len(upper_arc_3d) == n
        lo = [self.add_vert(p) for p in lower_arc_3d]
        hi = [self.add_vert(p) for p in upper_arc_3d]
        for k in range(n - 1):
            self.add_tri(lo[k], lo[k + 1], hi[k + 1])
            self.add_tri(lo[k], hi[k + 1], hi[k])

    def add_planar_face_with_pockets(
        self,
        outer_3d,
        pockets_2d,
        origin_3d,
        u_axis,
        v_axis,
        normal,
        circle_segs=72,
        bevel_rings=4,
    ):
        """Add a planar CCW face with smooth, rounded-rim recessed circular pockets.

        Each entry in `pockets_2d` is `(cu, cv, pocket_radius, pocket_depth, bevel_width)`.
        """
        outer_idx = []
        coords2d = {}
        for p in outer_3d:
            vi = self.add_vert(p)
            rel = v_sub(self.verts[vi], origin_3d)
            coords2d[vi] = (v_dot(rel, u_axis), v_dot(rel, v_axis))
            outer_idx.append(vi)

        if poly_area2([coords2d[i] for i in outer_idx]) < 0.0:
            outer_idx.reverse()

        # Verify every pocket stays strictly inside the flat face polygon and non-overlapping
        outer_pts2 = [coords2d[i] for i in outer_idx]
        for idx, (cu, cv, pocket_radius, _depth, bevel_width) in enumerate(pockets_2d):
            outer_r = pocket_radius + bevel_width
            min_edge = min(
                point_to_segment_dist2((cu, cv), outer_pts2[k], outer_pts2[(k + 1) % len(outer_pts2)])
                for k in range(len(outer_pts2))
            )
            if min_edge < outer_r + 0.35:
                raise RuntimeError(
                    f"Pocket at ({cu:.2f}, {cv:.2f}) too close to face edge "
                    f"(clearance {min_edge - outer_r:.2f} mm < 0.35 mm)"
                )
            for j in range(idx + 1, len(pockets_2d)):
                cu2, cv2, r2, _, bw2 = pockets_2d[j]
                dist = math.hypot(cu - cu2, cv - cv2)
                if dist < (outer_r + r2 + bw2 + 0.5):
                    raise RuntimeError(
                        f"Pockets ({cu:.2f},{cv:.2f}) and ({cu2:.2f},{cv2:.2f}) overlap (dist {dist:.2f} mm)"
                    )

        holes_cw = []
        for (cu, cv, pocket_radius, pocket_depth, bevel_width) in pockets_2d:
            profile = []
            for step in range(bevel_rings + 1):
                t = step / bevel_rings
                r = pocket_radius + bevel_width * (1.0 - t)
                d = pocket_depth * 0.5 * (1.0 - math.cos(math.pi * t))
                profile.append((r, d))

            rings_cw = []
            for ring_idx, (rad, depth) in enumerate(profile):
                ring = []
                for k in range(circle_segs):
                    ang = -2.0 * math.pi * k / circle_segs
                    pu = cu + rad * math.cos(ang)
                    pv = cv + rad * math.sin(ang)
                    p3 = v_sub(
                        v_add(origin_3d, v_add(v_scale(u_axis, pu), v_scale(v_axis, pv))),
                        v_scale(normal, depth),
                    )
                    vi = self.add_vert(p3)
                    if ring_idx == 0:
                        coords2d[vi] = (pu, pv)
                    ring.append(vi)
                rings_cw.append(ring)

            holes_cw.append(rings_cw[0])

            for r_i in range(len(rings_cw) - 1):
                upper = rings_cw[r_i]
                lower = rings_cw[r_i + 1]
                for k in range(circle_segs):
                    kn = (k + 1) % circle_segs
                    u0, u1 = upper[k], upper[kn]
                    l0, l1 = lower[k], lower[kn]
                    self.add_tri(u1, u0, l0)
                    self.add_tri(u1, l0, l1)

            floor_cw = rings_cw[-1]
            p_center = v_sub(
                v_add(origin_3d, v_add(v_scale(u_axis, cu), v_scale(v_axis, cv))),
                v_scale(normal, pocket_depth),
            )
            c_idx = self.add_vert(p_center)
            for k in range(circle_segs):
                kn = (k + 1) % circle_segs
                self.add_tri(c_idx, floor_cw[kn], floor_cw[k])

        merged = merge_holes_into_outer(outer_idx, holes_cw, coords2d)
        for (i0, i1, i2) in ear_clip(merged, coords2d):
            self.add_tri(i0, i1, i2)

    def verify_watertight(self):
        edge_counts = {}
        for (a, b, c) in self.tris:
            for (u, v) in ((a, b), (b, c), (c, a)):
                edge_counts[(u, v)] = edge_counts.get((u, v), 0) + 1
        bad = [
            (u, v, cnt, edge_counts.get((v, u), 0))
            for (u, v), cnt in edge_counts.items()
            if cnt != 1 or edge_counts.get((v, u), 0) != 1
        ]
        if bad:
            raise RuntimeError(f"Mesh is NOT watertight/manifold: {len(bad)} bad edges (e.g. {bad[:5]})")

        vol6 = 0.0
        for (a, b, c) in self.tris:
            va, vb, vc = self.verts[a], self.verts[b], self.verts[c]
            vol6 += v_dot(va, v_cross(vb, vc))
        volume_mm3 = vol6 / 6.0
        if volume_mm3 <= 0.0:
            raise RuntimeError(f"Mesh has inverted winding (volume = {volume_mm3:.2f} mm^3)")
        return volume_mm3

    def write_binary_stl(self, path: Path, header_text: str):
        header = header_text.encode("ascii", errors="ignore")[:80].ljust(80, b"\x00")
        with path.open("wb") as f:
            f.write(header)
            f.write(struct.pack("<I", len(self.tris)))
            for (a, b, c) in self.tris:
                va, vb, vc = self.verts[a], self.verts[b], self.verts[c]
                n = v_norm(v_cross(v_sub(vb, va), v_sub(vc, va)))
                f.write(
                    struct.pack(
                        "<12fH",
                        n[0], n[1], n[2],
                        va[0], va[1], va[2],
                        vb[0], vb[1], vb[2],
                        vc[0], vc[1], vc[2],
                        0,
                    )
                )

# ---------------------------------------------------------------------------
# Asymmetry verification
# ---------------------------------------------------------------------------

def verify_marker_asymmetry(markers):
    pts = [m["center_mm"] for m in markers]
    n = len(pts)
    sigs = [sorted(v_dist(pts[i], pts[j]) for j in range(n) if j != i) for i in range(n)]
    min_sig_diff = float("inf")
    for i in range(n):
        for j in range(i + 1, n):
            rms = math.sqrt(sum((a - b) ** 2 for a, b in zip(sigs[i], sigs[j])) / (n - 1))
            if rms < min_sig_diff:
                min_sig_diff = rms
    return min_sig_diff

# ---------------------------------------------------------------------------
# Main target definition
# ---------------------------------------------------------------------------

def pocket_geom(marker_dia_mm):
    """Return (pocket_dia, pocket_depth, bevel_width) for 6 mm or 3 mm stickers."""
    if marker_dia_mm >= 5.0:
        return (6.4, 0.5, 0.5)
    return (3.4, 0.4, 0.4)


def build_variant(variant_id, file_stem, side_specs, top_pockets, marker_desc):
    # Scalene base triangle corners (before rounding), max dimension <= 50 mm.
    base_corners = [
        (-25.0, -14.5),  # front-left
        (25.0, -11.0),   # front-right
        (-7.0, 28.5),    # back apex
    ]
    cx = sum(p[0] for p in base_corners) / 3.0
    cy = sum(p[1] for p in base_corners) / 3.0

    def scaled_corners(scale):
        return [(cx + (x - cx) * scale, cy + (y - cy) * scale) for (x, y) in base_corners]

    arc_segs = 10
    corner_r_base = 3.5

    z_chamfer = 0.5
    z_wall_top = 16.2
    z_top = 18.0

    scale_chamfer = 0.975
    scale_wall_bot = 1.0
    scale_wall_top = 0.72
    scale_top_deck = 0.65

    arcs_base = rounded_triangle_2d(scaled_corners(scale_chamfer), corner_r_base * scale_chamfer, arc_segs)
    arcs_wall_bot = rounded_triangle_2d(scaled_corners(scale_wall_bot), corner_r_base, arc_segs)
    arcs_wall_top = rounded_triangle_2d(scaled_corners(scale_wall_top), corner_r_base * scale_wall_top, arc_segs)

    shoulder_rings = []
    shoulder_steps = 4
    for s in range(1, shoulder_steps + 1):
        ang = 0.5 * math.pi * (s / shoulder_steps)
        z = z_wall_top + (z_top - z_wall_top) * math.sin(ang)
        sc = scale_wall_top - (scale_wall_top - scale_top_deck) * (1.0 - math.cos(ang))
        arcs_s = rounded_triangle_2d(scaled_corners(sc), corner_r_base * sc, arc_segs)
        shoulder_rings.append((z, arcs_s))

    mesh = MeshBuilder()
    markers = []
    marker_id = 1

    # 1. Flat bottom cap on Z = 0
    base_ring_3d = flatten_arcs(arcs_base, 0.0)
    base_center_idx = mesh.add_vert((cx, cy, 0.0))
    base_ring_idx = [mesh.add_vert(p) for p in base_ring_3d]
    n_ring = len(base_ring_idx)
    for k in range(n_ring):
        kn = (k + 1) % n_ring
        mesh.add_tri(base_center_idx, base_ring_idx[kn], base_ring_idx[k])

    # 2. Anti-elephant-foot bottom chamfer
    wall_bot_ring_3d = flatten_arcs(arcs_wall_bot, z_chamfer)
    mesh.stitch_rings(base_ring_3d, wall_bot_ring_3d)

    # 3. Three rounded corner ridges
    for c_i in range(3):
        lo_arc = [(x, y, z_chamfer) for (x, y) in arcs_wall_bot[c_i]]
        hi_arc = [(x, y, z_wall_top) for (x, y) in arcs_wall_top[c_i]]
        mesh.stitch_strip(lo_arc, hi_arc)

    # 4. Three planar sloped side faces with beveled pockets
    for (face_name, i, frac_pockets) in side_specs:
        i_next = (i + 1) % 3
        p_ba = (arcs_wall_bot[i][-1][0], arcs_wall_bot[i][-1][1], z_chamfer)
        p_bb = (arcs_wall_bot[i_next][0][0], arcs_wall_bot[i_next][0][1], z_chamfer)
        p_tb = (arcs_wall_top[i_next][0][0], arcs_wall_top[i_next][0][1], z_wall_top)
        p_ta = (arcs_wall_top[i][-1][0], arcs_wall_top[i][-1][1], z_wall_top)

        u_axis = v_norm(v_sub(p_bb, p_ba))
        edge_up = v_sub(p_ta, p_ba)
        normal = v_norm(v_cross(u_axis, edge_up))
        v_axis = v_norm(v_cross(normal, u_axis))
        origin = p_ba

        pockets_uv = []
        for (s, r, dia) in frac_pockets:
            pdia, pdepth, bwidth = pocket_geom(dia)
            bot = v_add(v_scale(p_ba, 1.0 - s), v_scale(p_bb, s))
            top = v_add(v_scale(p_ta, 1.0 - s), v_scale(p_tb, s))
            p3 = v_add(v_scale(bot, 1.0 - r), v_scale(top, r))
            rel = v_sub(p3, origin)
            pockets_uv.append((v_dot(rel, u_axis), v_dot(rel, v_axis), pdia * 0.5, pdepth, bwidth))
            markers.append({
                "id": marker_id,
                "face": face_name,
                "center_mm": round3(p3),
                "normal": round3(normal),
                "diameter_mm": dia,
                "pocket_diameter_mm": pdia,
                "pocket_depth_mm": pdepth,
            })
            marker_id += 1

        mesh.add_planar_face_with_pockets(
            [p_ba, p_bb, p_tb, p_ta],
            pockets_uv,
            origin,
            u_axis,
            v_axis,
            normal,
        )

    # 5. Smooth 4-ring rounded top shoulder
    prev_ring_3d = flatten_arcs(arcs_wall_top, z_wall_top)
    for (z_s, arcs_s) in shoulder_rings:
        curr_ring_3d = flatten_arcs(arcs_s, z_s)
        mesh.stitch_rings(prev_ring_3d, curr_ring_3d)
        prev_ring_3d = curr_ring_3d

    # 6. Flat top deck on Z = 18.0
    top_origin = (cx, cy, z_top)
    top_u = (1.0, 0.0, 0.0)
    top_v = (0.0, 1.0, 0.0)
    top_n = (0.0, 0.0, 1.0)
    top_pockets_uv = []
    for (u, v, dia) in top_pockets:
        pdia, pdepth, bwidth = pocket_geom(dia)
        top_pockets_uv.append((u, v, pdia * 0.5, pdepth, bwidth))
        p3 = v_add(top_origin, v_add(v_scale(top_u, u), v_scale(top_v, v)))
        markers.append({
            "id": marker_id,
            "face": "top",
            "center_mm": round3(p3),
            "normal": round3(top_n),
            "diameter_mm": dia,
            "pocket_diameter_mm": pdia,
            "pocket_depth_mm": pdepth,
        })
        marker_id += 1

    mesh.add_planar_face_with_pockets(
        prev_ring_3d,
        top_pockets_uv,
        top_origin,
        top_u,
        top_v,
        top_n,
    )

    volume_mm3 = mesh.verify_watertight()
    min_sig_rms = verify_marker_asymmetry(markers)
    if min_sig_rms < 0.7:
        raise RuntimeError(f"[{variant_id}] Marker constellation too symmetric (min signature RMS {min_sig_rms:.2f} mm)")

    xs = [v[0] for v in mesh.verts]
    ys = [v[1] for v in mesh.verts]
    zs = [v[2] for v in mesh.verts]
    bbox = {
        "min_mm": round3((min(xs), min(ys), min(zs))),
        "max_mm": round3((max(xs), max(ys), max(zs))),
        "size_mm": round3((max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs))),
    }

    look = (0.0, 0.0, 9.0)
    def orbit_pos(dist_mm, azim_deg, elev_deg):
        az = math.radians(azim_deg)
        el = math.radians(elev_deg)
        horiz = dist_mm * math.cos(el)
        return round3((
            look[0] + horiz * math.sin(az),
            look[1] - horiz * math.cos(az),
            look[2] + dist_mm * math.sin(el),
        ))

    waypoints = [
        {"id": 1, "label": "Start / Front Lock", "camera_pos_mm": orbit_pos(300.0, 0.0, 42.0), "look_at_mm": round3(look), "up_hint": [0.0, 0.0, 1.0], "pos_tol_mm": 25.0, "angle_tol_deg": 12.0, "target_speed_mm_s": 100.0},
        {"id": 2, "label": "Right-Front Sweep", "camera_pos_mm": orbit_pos(300.0, 60.0, 40.0), "look_at_mm": round3(look), "up_hint": [0.0, 0.0, 1.0], "pos_tol_mm": 25.0, "angle_tol_deg": 12.0, "target_speed_mm_s": 100.0},
        {"id": 3, "label": "Right-Back Sweep", "camera_pos_mm": orbit_pos(300.0, 135.0, 45.0), "look_at_mm": round3(look), "up_hint": [0.0, 0.0, 1.0], "pos_tol_mm": 25.0, "angle_tol_deg": 12.0, "target_speed_mm_s": 100.0},
        {"id": 4, "label": "Left-Back Sweep", "camera_pos_mm": orbit_pos(300.0, -135.0, 45.0), "look_at_mm": round3(look), "up_hint": [0.0, 0.0, 1.0], "pos_tol_mm": 25.0, "angle_tol_deg": 12.0, "target_speed_mm_s": 100.0},
        {"id": 5, "label": "Left-Front Sweep", "camera_pos_mm": orbit_pos(300.0, -60.0, 40.0), "look_at_mm": round3(look), "up_hint": [0.0, 0.0, 1.0], "pos_tol_mm": 25.0, "angle_tol_deg": 12.0, "target_speed_mm_s": 100.0},
        {"id": 6, "label": "Top Close-Up", "camera_pos_mm": orbit_pos(230.0, 0.0, 78.0), "look_at_mm": round3(look), "up_hint": [0.0, 1.0, 0.0], "pos_tol_mm": 25.0, "angle_tol_deg": 15.0, "target_speed_mm_s": 85.0},
        {"id": 7, "label": "Loop Closure / Finish", "camera_pos_mm": orbit_pos(300.0, 0.0, 42.0), "look_at_mm": round3(look), "up_hint": [0.0, 0.0, 1.0], "pos_tol_mm": 25.0, "angle_tol_deg": 12.0, "target_speed_mm_s": 100.0},
    ]

    out_dir = Path(__file__).resolve().parent
    stl_path = out_dir / f"{file_stem}.stl"
    json_path = out_dir / f"{file_stem}.json"

    mesh.write_binary_stl(stl_path, f"Open3DScan {variant_id} (rounded triangle, {len(markers)} pockets, mm)")
    stl_sha256 = hashlib.sha256(stl_path.read_bytes()).hexdigest()

    spec = {
        "schema_version": "bench-target-v1",
        "target_id": variant_id,
        "stl_file": stl_path.name,
        "stl_sha256": stl_sha256,
        "units": "mm",
        "triangles": len(mesh.tris),
        "vertices": len(mesh.verts),
        "volume_mm3": round(volume_mm3, 2),
        "bounding_box": bbox,
        "marker_count": len(markers),
        "asymmetry_min_signature_rms_mm": round(min_sig_rms, 3),
        "print_spec": {
            "material": "Matte gray or matte white PLA (avoid glossy/black)",
            "layer_height_mm": 0.2,
            "infill_pct": 15,
            "supports": False,
            "marker_type": marker_desc,
        },
        "markers": markers,
        "waypoints": waypoints,
    }
    json_path.write_text(json.dumps(spec, indent=2) + "\n", encoding="utf-8")
    print(f"[{variant_id}] {stl_path.name}: {len(mesh.verts)} verts, {len(mesh.tris)} tris, "
          f"vol={volume_mm3 / 1000.0:.1f} cm^3, markers={len(markers)}, min_asym={min_sig_rms:.2f} mm, watertight=OK")


def build_target():
    # 1. 6 mm variant (default bench-target-v1 + bench-target-v1-6mm)
    side_6mm = [
        ("front", 0, [(0.22, 0.34, 6.0), (0.78, 0.62, 6.0)]),
        ("right", 1, [(0.22, 0.62, 6.0), (0.74, 0.34, 6.0)]),
        ("left",  2, [(0.34, 0.34, 6.0), (0.78, 0.60, 6.0)]),
    ]
    top_6mm = [(-7.4, -4.4, 6.0), (4.2, -3.2, 6.0), (-1.8, 7.2, 6.0)]
    build_variant("triangle-v1-6mm", "bench-target-v1-6mm", side_6mm, top_6mm, "9x 6 mm matte retro-reflective dots")
    # Keep legacy bench-target-v1.{stl,json} synced to 6mm for backwards compatibility
    build_variant("triangle-v1", "bench-target-v1", side_6mm, top_6mm, "9x 6 mm matte retro-reflective dots")

    # 2. 3 mm variant (12x 3 mm pockets: 3 top + 3 per sloped face)
    side_3mm = [
        ("front", 0, [(0.18, 0.32, 3.0), (0.50, 0.68, 3.0), (0.82, 0.36, 3.0)]),
        ("right", 1, [(0.20, 0.64, 3.0), (0.52, 0.28, 3.0), (0.80, 0.60, 3.0)]),
        ("left",  2, [(0.22, 0.36, 3.0), (0.48, 0.70, 3.0), (0.78, 0.42, 3.0)]),
    ]
    top_3mm = [(-8.0, -4.6, 3.0), (6.4, -3.4, 3.0), (-2.2, 8.6, 3.0)]
    build_variant("triangle-v1-3mm", "bench-target-v1-3mm", side_3mm, top_3mm, "12x 3 mm matte retro-reflective dots")

    # 3. Mixed 3 mm + 6 mm variant (4x 6 mm + 5x 3 mm = 9 markers; every view sees BOTH sizes!)
    side_mixed = [
        ("front", 0, [(0.22, 0.36, 6.0), (0.76, 0.62, 3.0)]),
        ("right", 1, [(0.22, 0.60, 3.0), (0.74, 0.36, 6.0)]),
        ("left",  2, [(0.32, 0.36, 6.0), (0.78, 0.60, 3.0)]),
    ]
    top_mixed = [(-7.4, -4.4, 6.0), (5.2, -3.4, 3.0), (-2.0, 7.8, 3.0)]
    build_variant("triangle-v1-mixed", "bench-target-v1-mixed", side_mixed, top_mixed, "4x 6 mm + 5x 3 mm matte retro-reflective dots")


if __name__ == "__main__":
    build_target()

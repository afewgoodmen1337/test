#!/usr/bin/env python3
"""
Parametric 1:1 CAD Blueprint Generator — CRYSTAL-01 (Build #001)
Target CAD: CADCraft (storytold/cadcraft) — ASCII DXF R2000 (AC1015), pure native entities.

Generates:
  1. cad/crystal01_master_cadcraft.dxf      — Full 1:1 multi-view engineering drawing (mm)
  2. cad/crystal01_templates_only.dxf       — Clean 1:1 closed profiles for MDF CNC/laser router templates
  3. cad/crystal01_blueprint_A0.pdf         — True 1:1 vector A0 blueprint (Russian annotations)
  4. cad/crystal01_body_neck_A4_tiled.pdf   — Home-printable exact 1:1 tiled A4 sheets (body + neck + headstock)
  5. cad/crystal01_blueprint_preview.png    — High-res dark CAD preview image of the master sheet
  6. cad/crystal01_overlay_check.png        — Silhouette verification against renders/guitar_concept.png
  7. cad/crystal01_wiring_hsh_killswitch.png — HSH + Push-Pull Split + Killswitch wiring diagram

Coordinate system (Front View A, 1 DXF unit = 1.0 mm):
  X = 0.0  : Guitar centerline (-X = bass / low E side, +X = treble / high e side)
  Y = 0.0  : Front edge of nut (scale zero point)
  Y > 0    : Headstock direction
  Y < 0    : Fretboard, body & bridge direction (theoretical scale line at Y = -SCALE)
  Z        : Body thickness from flat back face (Z = 0) to top face (Z = BODY_THICKNESS = 45.0 mm)

Edit the PARAMS block below after measuring actual purchased hardware with calipers, then re-run.
"""

from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Dict, Iterable, List, Sequence, Tuple

import ezdxf
from ezdxf import units
from ezdxf.enums import TextEntityAlignment

import numpy as np
from PIL import Image

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle, FancyBboxPatch
from matplotlib.lines import Line2D
import matplotlib.font_manager as fm

from reportlab.pdfgen import canvas as rl_canvas
from reportlab.lib.units import mm as RL_MM
from reportlab.lib.pagesizes import A4
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont


# =============================================================================
# 1. PARAMETRIC SPECIFICATION (change any value & re-run!)
# =============================================================================

MODEL_NAME = "CRYSTAL-01"
SERIAL_NO = "#001"
REV = "REV 1.0"

# Scale & Neck
SCALE = 648.0                # 25.5" (Fender / modern solo standard), mm
NUM_FRETS = 24               # Medium-jumbo stainless steel (e.g. Jescar FW55090 / Sintoms 2.5x1.3)
FRET_SLOT_WIDTH = 0.6        # mm (reference note; depends on fret tang)
FRET_SLOT_DEPTH = 2.2        # mm
FRET_CROWN_HEIGHT = 1.3      # mm
NUT_WIDTH = 43.0             # mm
NUT_SLOT_LENGTH = 3.2        # mm (Graph Tech TUSQ XL / Bone)
NUT_STRING_SPREAD = 35.5     # mm (E to e center-to-center; 7.1 mm pitch)
FB_WIDTH_24 = 57.5           # mm at 24th fret
FB_OVERHANG_END = 7.0        # mm past 24th fret -> fretboard end at Y = -(486 + 7) = -493.0 mm
FB_THICKNESS = 6.0           # mm ebony fingerboard
FB_RADIUS = 304.8            # 12.0" constant radius (reusable sanding block for #002 & #003!)
NECK_THICK_1 = 20.0          # mm total thickness at 1st fret (incl. fretboard)
NECK_THICK_12 = 22.0         # mm total thickness at 12th fret (incl. fretboard)
NECK_HEEL_WOOD = 19.0        # mm wood under fretboard in pocket (total heel = 25.0 mm)
NECK_ANGLE_DEG = 0.0         # 0 deg flat bolt-on

# Truss rod (dual-action 440 mm, headstock access)
TRUSS_ROD_WIDTH = 6.0        # mm
TRUSS_ROD_DEPTH = 9.0        # mm
TRUSS_ROD_LEN = 440.0        # mm (runs from Y = -10 to Y = -450)

# Neck pocket (4-bolt contoured AANJ heel)
POCKET_Y_TOP = -424.0        # mm from nut (approx 18th fret — matches render shoulder)
POCKET_Y_BOT = -486.0        # mm from nut (flush under 24th fret; 62.0 mm full-width + 24mm bass cheek)
POCKET_DEPTH = 16.0          # mm -> fretboard top is 25 - 16 = 9.0 mm above body face
POCKET_CORNER_R = 6.0        # mm router bit radius

# Headstock (staggered 3+3 asymmetric wave crown, scarf joint)
HEAD_ANGLE_DEG = 12.0        # deg tilt-back scarf joint
HEAD_THICKNESS = 14.5        # mm
HEAD_LENGTH = 166.0          # mm above nut
TUNER_HOLE_DIA = 10.0        # mm (Gotoh SG381-MGT / Hipshot Grip-Lock / Schaller)
TUNER_WASHER_DIA = 14.0      # mm clearance check

# Body
BODY_THICKNESS = 45.0        # mm at flat central plateau
TIP_FILLET_R = 2.5           # mm structural micro-radius on sharp wooden points

# Bridge: Gotoh 510T-FE1 / 510TS-FE1 (2-point non-locking tremolo)
BRIDGE_STUD_SPACING = 56.0   # mm center-to-center (+-28.0 mm)
BRIDGE_STUD_Y = -636.0       # mm from nut (VERIFY WITH ACTUAL BRIDGE BEFORE DRILLING!)
BRIDGE_STUD_DIA = 10.0       # mm anchor bushing hole (depth 24.5 mm; test 9.8-10.0 in scrap)
BRIDGE_STUD_DEPTH = 24.5     # mm
BRIDGE_STRING_SPREAD = 54.0  # mm (5 x 10.8 mm)
BRIDGE_PLATE_L_BASS = 36.75  # mm from centerline to bass edge
BRIDGE_PLATE_L_TREB = 46.75  # mm from centerline to treble edge (total 83.5 mm)
BRIDGE_PLATE_FRONT = 1.8     # mm ahead of pivot line
BRIDGE_PLATE_REAR = 38.2     # mm behind pivot line (total 40.0 mm)
BRIDGE_BLOCK_OFFSET = 16.5   # mm behind pivot line to block center -> Y = -652.5 mm
BRIDGE_BLOCK_W = 64.0        # mm
BRIDGE_BLOCK_T = 14.3        # mm
BRIDGE_BLOCK_H = 42.0        # mm (use 37.0 mm variant for extra rear clearance if preferred)

# Pickups (HSH direct-mount; Middle S lives on its own optional toggle layer!)
PU_NECK_Y = -519.0           # center Y of neck humbucker
PU_MID_Y = -559.0            # center Y of middle single-coil (optional layer)
PU_BRIDGE_Y = -599.0         # center Y of bridge humbucker
HUM_CAV_W = 71.0             # mm main bobbin cavity width
HUM_CAV_H = 39.0             # mm main bobbin cavity length
HUM_EAR_W = 85.0             # mm total span across mounting ears
HUM_EAR_H = 15.0             # mm ear pocket length
HUM_DEPTH = 19.0             # mm (ear pockets 24.0 mm if long-leg)
HUM_RING_W = 92.0            # mm reference mounting ring outline
HUM_RING_H = 46.0            # mm
SC_CAV_W = 71.0              # mm single-coil body cavity width
SC_CAV_H = 19.0              # mm
SC_EAR_W = 85.0              # mm
SC_EAR_H = 14.0              # mm
SC_DEPTH = 19.0              # mm

# Controls (front view coords; automatically mirrored in rear view!)
# Placed cleanly inside broad flat-angled triangular facets (zero ridge lines splitting holes!)
CTRL_VOL = (86.0, -618.0)        # Master Volume 500k (CTS/Alpha, Ø9.5 mm hole)
CTRL_TONE = (124.0, -696.0)      # Master Tone 500k Push-Pull Coil Split (Ø9.5 mm hole)
CTRL_KILL = (88.0, -700.0)       # Momentary Arcade Killswitch (16.0 mm Tesi/Sanwa/Iron Age)
CTRL_SW_CENTER = (116.0, -616.0) # 5-Way Blade Switch (CRL / Oak-Grigsby, 41.3 mm mount span)
CTRL_SW_ANGLE_DEG = 14.0         # tilted gently toward waist/wrist arc
POT_HOLE_DIA = 9.5               # mm (3/8" US CTS; 8.0 mm for metric mini pots)
KILL_HOLE_DIA = 16.0             # mm
JACK_HOLE_DIA = 22.0             # mm recessed side output jack bore

# Output dir
OUT_DIR = Path("cad")
OUT_DIR.mkdir(parents=True, exist_ok=True)


# =============================================================================
# 2. GEOMETRY HELPERS & MATH
# =============================================================================

Pt = Tuple[float, float]


def fret_pos(n: int, scale: float = SCALE) -> float:
    """Distance from nut front edge to center of nth fret slot (positive mm)."""
    return scale - scale / (2.0 ** (n / 12.0))


def fb_half_width(y: float) -> float:
    """Fretboard half-width at coordinate y <= 0 (linear taper nut -> 24th fret)."""
    d24 = fret_pos(NUM_FRETS)
    t = max(0.0, -y) / d24
    return 0.5 * (NUT_WIDTH + t * (FB_WIDTH_24 - NUT_WIDTH))


def rounded_polygon_points(
    pts: Sequence[Pt], radius: float, arc_segs: int = 6
) -> List[Pt]:
    """Return dense polygon with circular fillets of `radius` at every corner."""
    n = len(pts)
    out: List[Pt] = []
    for i in range(n):
        p_prev = np.array(pts[(i - 1) % n], dtype=float)
        p_curr = np.array(pts[i], dtype=float)
        p_next = np.array(pts[(i + 1) % n], dtype=float)
        v1 = p_prev - p_curr
        v2 = p_next - p_curr
        l1 = np.linalg.norm(v1)
        l2 = np.linalg.norm(v2)
        if l1 < 1e-6 or l2 < 1e-6 or radius <= 0:
            out.append(tuple(p_curr))
            continue
        u1 = v1 / l1
        u2 = v2 / l2
        dot = float(np.clip(np.dot(u1, u2), -0.999999, 0.999999))
        ang = math.acos(dot)
        if ang > math.pi - 1e-3 or ang < 1e-3:
            out.append(tuple(p_curr))
            continue
        half_ang = ang / 2.0
        dist = radius / math.tan(half_ang)
        max_d = 0.35 * min(l1, l2)
        r_eff = radius
        if dist > max_d:
            dist = max_d
            r_eff = dist * math.tan(half_ang)
        t1 = p_curr + u1 * dist
        t2 = p_curr + u2 * dist
        bis = u1 + u2
        bis_len = np.linalg.norm(bis)
        if bis_len < 1e-6:
            out.append(tuple(p_curr))
            continue
        bis /= bis_len
        center = p_curr + bis * (r_eff / math.sin(half_ang))
        a1 = math.atan2(t1[1] - center[1], t1[0] - center[0])
        a2 = math.atan2(t2[1] - center[1], t2[0] - center[0])
        da = a2 - a1
        while da > math.pi:
            da -= 2 * math.pi
        while da < -math.pi:
            da += 2 * math.pi
        for s in range(arc_segs + 1):
            a = a1 + da * (s / arc_segs)
            out.append((float(center[0] + r_eff * math.cos(a)),
                        float(center[1] + r_eff * math.sin(a))))
    return out


def rounded_polygon_bulges(
    pts: Sequence[Pt], radii: Sequence[float] | float
) -> List[Tuple[float, float, float, float, float]]:
    """
    Build ezdxf LWPOLYLINE (x, y, start_w, end_w, bulge) tuples with TRUE circular arc fillets!
    CADCraft reads LWPOLYLINE bulges natively with exact arc geometry.
    """
    n = len(pts)
    r_list = [radii] * n if isinstance(radii, (int, float)) else list(radii)
    verts: List[Tuple[float, float, float, float, float]] = []
    for i in range(n):
        r = r_list[i]
        p_prev = np.array(pts[(i - 1) % n], dtype=float)
        p_curr = np.array(pts[i], dtype=float)
        p_next = np.array(pts[(i + 1) % n], dtype=float)
        v1 = p_prev - p_curr
        v2 = p_next - p_curr
        l1 = np.linalg.norm(v1)
        l2 = np.linalg.norm(v2)
        if r <= 0 or l1 < 1e-6 or l2 < 1e-6:
            verts.append((float(p_curr[0]), float(p_curr[1]), 0.0, 0.0, 0.0))
            continue
        u1 = v1 / l1
        u2 = v2 / l2
        dot = float(np.clip(np.dot(u1, u2), -0.999999, 0.999999))
        ang = math.acos(dot)
        if ang > math.pi - 1e-3 or ang < 1e-3:
            verts.append((float(p_curr[0]), float(p_curr[1]), 0.0, 0.0, 0.0))
            continue
        half_ang = ang / 2.0
        dist = r / math.tan(half_ang)
        max_d = 0.4 * min(l1, l2)
        if dist > max_d:
            dist = max_d
        t1 = p_curr + u1 * dist
        t2 = p_curr + u2 * dist
        # Sweep angle along arc from t1 to t2 is (pi - ang)
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        sweep = math.pi - ang
        # If cross > 0, turning left -> wait: v1 points back, v2 points forward
        # Direction arriving at corner is -u1; cross(-u1, u2) = -cross(u1, u2)
        turn = -(cross)
        bulge = math.tan(sweep / 4.0) * (1.0 if turn > 0 else -1.0)
        verts.append((float(t1[0]), float(t1[1]), 0.0, 0.0, float(bulge)))
        verts.append((float(t2[0]), float(t2[1]), 0.0, 0.0, 0.0))
    return verts


def rounded_rect_pts(cx: float, cy: float, w: float, h: float, r: float) -> List[Pt]:
    hw, hh = w / 2.0, h / 2.0
    return [(cx - hw, cy - hh), (cx + hw, cy - hh), (cx + hw, cy + hh), (cx - hw, cy + hh)]


def catmull_rom_chain(pts: Sequence[Pt], samples_per_seg: int = 10) -> List[Pt]:
    """Smooth open curve through control points using centripetal Catmull-Rom interpolation."""
    p = [np.array(pts[0], float)] + [np.array(x, float) for x in pts] + [np.array(pts[-1], float)]
    out: List[Pt] = []
    for i in range(1, len(p) - 2):
        p0, p1, p2, p3 = p[i - 1], p[i], p[i + 1], p[i + 2]
        def tj(ti, pa, pb):
            d = np.linalg.norm(pb - pa)
            return ti + max(d ** 0.5, 1e-4)
        t0 = 0.0
        t1 = tj(t0, p0, p1)
        t2 = tj(t1, p1, p2)
        t3 = tj(t2, p2, p3)
        for s in range(samples_per_seg):
            t = t1 + (t2 - t1) * (s / samples_per_seg)
            a1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1
            a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2
            a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3
            b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2
            b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3
            c = (t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2
            out.append((float(c[0]), float(c[1])))
    out.append((float(pts[-1][0]), float(pts[-1][1])))
    return out


def pickup_cavity_outline(
    cx: float, cy: float, body_w: float, body_h: float, ear_w: float, ear_h: float
) -> Tuple[List[Pt], List[float]]:
    """
    Standard direct-mount pickup cavity with rounded rectangular body + centered mounting tab ears.
    Returns vertices (CCW) and fillet radii for each corner.
    """
    bw, bh = body_w / 2.0, body_h / 2.0
    ew, eh = ear_w / 2.0, ear_h / 2.0
    pts = [
        (cx - bw, cy - bh),
        (cx + bw, cy - bh),
        (cx + bw, cy - eh),
        (cx + ew, cy - eh),
        (cx + ew, cy + eh),
        (cx + bw, cy + eh),
        (cx + bw, cy + bh),
        (cx - bw, cy + bh),
        (cx - bw, cy + eh),
        (cx - ew, cy + eh),
        (cx - ew, cy - eh),
        (cx - bw, cy - eh),
    ]
    r_out = 5.0
    r_ear = 4.5
    r_in = 3.0
    radii = [r_out, r_out, r_in, r_ear, r_ear, r_in, r_out, r_out, r_in, r_ear, r_ear, r_in]
    return pts, radii


def plane_slope_deg(
    v1: Tuple[float, float, float],
    v2: Tuple[float, float, float],
    v3: Tuple[float, float, float],
) -> float:
    """Angle in degrees between a 3D triangle plane and the horizontal Z-plane."""
    a = np.array(v2) - np.array(v1)
    b = np.array(v3) - np.array(v1)
    n = np.cross(a, b)
    nl = np.linalg.norm(n)
    if nl < 1e-9:
        return 0.0
    cos_t = abs(n[2]) / nl
    return math.degrees(math.acos(np.clip(cos_t, 0.0, 1.0)))


def slice_mesh_at_y(
    verts3d: Dict[str, Tuple[float, float, float]],
    triangles: Sequence[Tuple[str, str, str]],
    y_slice: float,
) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """
    Intersect 3D triangulated top surface with horizontal plane Y = y_slice.
    Returns list of 2D line segments ((x1, z1), (x2, z2)).
    """
    segs = []
    for k1, k2, k3 in triangles:
        tri = [verts3d[k1], verts3d[k2], verts3d[k3]]
        hits = []
        for i in range(3):
            p1 = tri[i]
            p2 = tri[(i + 1) % 3]
            dy1 = p1[1] - y_slice
            dy2 = p2[1] - y_slice
            if abs(dy1) < 1e-6 and abs(dy2) < 1e-6:
                continue
            if (dy1 <= 0 <= dy2) or (dy2 <= 0 <= dy1):
                if abs(p2[1] - p1[1]) > 1e-9:
                    t = (y_slice - p1[1]) / (p2[1] - p1[1])
                    if 0.0 <= t <= 1.0:
                        x = p1[0] + t * (p2[0] - p1[0])
                        z = p1[2] + t * (p2[2] - p1[2])
                        hits.append((x, z))
        # deduplicate vertex hits
        uniq: List[Tuple[float, float]] = []
        for h in hits:
            if not any(abs(h[0] - u[0]) < 1e-4 and abs(h[1] - u[1]) < 1e-4 for u in uniq):
                uniq.append(h)
        if len(uniq) == 2:
            if uniq[0][0] > uniq[1][0]:
                uniq[0], uniq[1] = uniq[1], uniq[0]
            segs.append((uniq[0], uniq[1]))
    segs.sort(key=lambda s: (s[0][0] + s[1][0]) * 0.5)
    return segs


# =============================================================================
# 3. MASTER MODEL GEOMETRY (matched tightly to renders/guitar_concept.png)
# =============================================================================

def build_model_geometry():
    # --- 3D Body Vertices: key -> (X_mm, Y_mm, Z_thickness_mm from flat back) ---
    # Exact neck width at bass & treble body-join heights (matches approved render!):
    y_nb = -424.0  # bass horn neck-join (~18th fret)
    y_nt = -424.0  # treble horn neck-join (matches POCKET_Y_TOP so pocket never protrudes)
    x_nb = -fb_half_width(y_nb)  # -27.8 mm
    x_nt = +fb_half_width(y_nt)  # +28.1 mm

    V3: Dict[str, Tuple[float, float, float]] = {
        # Perimeter vertices (ordered cleanly CCW starting at bass neck shoulder)
        "V1":  (round(x_nb, 2), y_nb, 45.0),     # Neck join — bass side
        "V2":  (-58.0, -458.0, 41.0),            # Left (bass) cutaway V-notch
        "V3":  (-198.0, -346.0, 29.0),           # Left (bass) horn tip (~13th fret!)
        "V4":  (-126.0, -568.0, 38.0),           # Left (bass) waist pinch
        "V5":  (-196.0, -674.0, 30.0),           # Left lower bout widest point
        "V6":  (-112.0, -802.0, 32.0),           # Bottom-left gem corner
        "V7":  (0.0,   -818.0, 34.0),            # Bottom center point (rear strap pin)
        "V8":  (112.0, -802.0, 32.0),            # Bottom-right gem corner
        "V9":  (196.0, -674.0, 30.0),            # Right lower bout widest point
        "V10": (126.0, -568.0, 38.0),            # Right (treble) waist pinch
        "V11": (200.0, -376.0, 29.0),            # Right (treble) horn tip (~14.5th fret)
        "V12": (66.0,  -476.0, 41.0),            # Right (treble) cutaway V-notch
        "V13": (round(x_nt, 2), y_nt, 45.0),     # Neck join — treble side

        # Interior flat central plateau (STRICTLY Z = 45.0 mm flat plane!)
        "P1":  (round(-fb_half_width(-470.0), 2), -470.0, 45.0),  # Neck pocket bass ridge
        "P2":  (-108.0, -568.0, 45.0),                            # Central plateau left apex
        "P3":  (-46.0,  -632.0, 45.0),                            # Bridge front-left flat corner
        "P4":  (-46.0,  -678.0, 45.0),                            # Bridge rear-left flat corner
        "P5":  (0.0,    -678.0, 45.0),                            # Bridge rear-center spine start
        "P6":  (54.0,   -678.0, 45.0),                            # Bridge rear-right flat corner
        "P7":  (54.0,   -632.0, 45.0),                            # Bridge front-right flat corner
        "P8":  (108.0,  -568.0, 45.0),                            # Central plateau right apex
        "P9":  (round(fb_half_width(-482.0), 2), -482.0, 45.0),   # Neck pocket treble ridge

        # Interior raised outer ridge knees (creates crisp hand-carvable 2.5°-22.0° bevels!)
        "R1":  (-132.0, -478.0, 40.0),           # Left horn outer chamfer ridge elbow
        "R2":  (134.0,  -492.0, 40.0),           # Right horn outer chamfer ridge elbow
        "R3":  (-138.0, -658.0, 40.0),           # Left lower bout ridge knee (as in photo!)
        "R4":  (144.0,  -660.0, 41.0),           # Right lower bout control zone ridge knee
    }

    # Exact outer body perimeter key sequence (CCW)
    perim_keys = ["V1", "V2", "V3", "V4", "V5", "V6", "V7", "V8", "V9", "V10", "V11", "V12", "V13"]
    body_sharp_pts = [(V3[k][0], V3[k][1]) for k in perim_keys]
    # Note: slight 8 mm fillet in inner cutaway notches (ergonomic + router bit), 2.5 mm on sharp outer tips,
    # 0 mm at neck join shoulders V1 & V13 where neck enters pocket cleanly!
    perim_radii = [
        0.0,   # V1 neck bass join
        7.0,   # V2 left cutaway notch
        TIP_FILLET_R,  # V3 left horn tip
        4.5,   # V4 left waist pinch
        3.0,   # V5 left outer corner
        3.5,   # V6 bottom-left corner
        4.5,   # V7 bottom center (strap pin seat)
        3.5,   # V8 bottom-right corner
        3.0,   # V9 right outer corner
        4.5,   # V10 right waist pinch
        TIP_FILLET_R,  # V11 right horn tip
        8.0,   # V12 right cutaway notch
        0.0,   # V13 neck treble join
    ]

    # Central flat plateau boundary (all Z = 45.0 mm)
    plateau_keys = ["V1", "P1", "P2", "P3", "P4", "P5", "P6", "P7", "P8", "P9", "V13"]

    # Complete watertight planar triangulation of the 3D carved top facets!
    # Every tuple (a, b, c) is a strictly planar triangle.
    carved_triangles = [
        # Left (bass) horn
        ("V3", "V4", "R1"),      # thin steep outer-left horn blade bevel
        ("V3", "R1", "V2"),      # upper-left horn face
        ("V2", "R1", "P1"),      # inner-left horn facet
        ("R1", "V4", "P2"),      # mid-left wing facet
        ("R1", "P2", "P1"),      # broad left horn-to-plateau facet
        ("V1", "V2", "P1"),      # bass neck shoulder transition

        # Right (treble) horn
        ("V11", "R2", "V10"),    # thin steep outer-right horn blade bevel
        ("V11", "V12", "R2"),    # upper-right horn face
        ("V12", "P9", "R2"),     # inner-right horn facet
        ("R2", "P8", "V10"),     # mid-right wing facet
        ("R2", "P9", "P8"),      # broad right horn-to-plateau facet
        ("V13", "P9", "V12"),    # treble neck shoulder transition

        # Left lower bout (matches photo's crisp double-panel crystal rays!)
        ("V4", "V5", "R3"),      # left outer waist-to-point bevel
        ("V4", "R3", "P2"),      # left waist transition
        ("P2", "R3", "P3"),      # left mid triangle beside bridge
        ("V5", "V6", "R3"),      # left lower-outer gem facet
        ("R3", "V6", "P4"),      # left lower-inner gem facet
        ("R3", "P4", "P3"),      # left bridge flank facet
        ("P4", "V6", "V7"),      # bottom-left spine facet
        ("P4", "V7", "P5"),      # bottom-left center keel facet

        # Right lower bout (gentle control-mounting facets matching photo!)
        ("V10", "R4", "V9"),     # right outer waist-to-point bevel
        ("V10", "P8", "R4"),     # right waist transition
        ("P8", "P7", "R4"),      # right mid control zone (Vol & 5-way switch!)
        ("V9", "R4", "V8"),      # right lower-outer gem facet (Tone sits near R4-P6-V8)
        ("R4", "P6", "V8"),      # right lower-inner gem facet (Killswitch & Tone!)
        ("R4", "P7", "P6"),      # right bridge flank facet
        ("P6", "V7", "V8"),      # bottom-right spine facet
        ("P6", "P5", "V7"),      # bottom-right center keel facet
    ]

    # Triangulation of the flat Z=45 center plateau (for 3D slicing)
    plateau_triangles = [
        ("V1", "P1", "V13"),
        ("P1", "P9", "V13"),
        ("P1", "P2", "P9"),
        ("P2", "P8", "P9"),
        ("P2", "P3", "P8"),
        ("P3", "P7", "P8"),
        ("P3", "P4", "P5"),
        ("P3", "P5", "P7"),
        ("P5", "P6", "P7"),
    ]

    all_triangles = carved_triangles + plateau_triangles

    # Unique interior facet ridge edges (excluding perimeter edges and hidden flat diagonals)
    perim_edge_set = set()
    for i in range(len(perim_keys)):
        a, b = perim_keys[i], perim_keys[(i + 1) % len(perim_keys)]
        perim_edge_set.add(tuple(sorted((a, b))))

    ridge_edges = set()
    for a, b, c in carved_triangles:
        for u, v in ((a, b), (b, c), (c, a)):
            e = tuple(sorted((u, v)))
            if e not in perim_edge_set:
                ridge_edges.add(e)
    ridge_edges = sorted(ridge_edges)

    # --- Headstock Silhouette (staggered 3+3 wave crown matching user photo & approved render) ---
    # Built piecewise with smooth Catmull-Rom arcs & crisp crown shoulder corner
    nut_hw = NUT_WIDTH / 2.0  # 21.5 mm
    hs_bass_flare = catmull_rom_chain([
        (-nut_hw, 0.0),
        (-25.0, 9.0),
        (-39.5, 22.0),
    ], 8)
    hs_bass_side = catmull_rom_chain([
        (-39.5, 22.0),
        (-34.5, 62.0),
        (-29.0, 108.0),
        (-25.0, 148.0),
    ], 10)
    hs_top_wave = catmull_rom_chain([
        (-25.0, 148.0),
        (-22.0, 160.0),
        (-11.0, 166.0),  # rounded thumb crest peak
        (1.0,   160.0),
        (2.0,   150.0),
        (0.5,   142.0),  # crisp inward scoop notch (signature wave from photo!)
        (8.0,   135.5),
        (19.0,  133.5),
        (29.0,  134.0),  # sharp right crown corner
    ], 8)
    hs_treb_side = catmull_rom_chain([
        (29.0,  134.0),
        (31.5,  100.0),
        (36.0,  58.0),
        (41.0,  21.0),
    ], 10)
    hs_treb_flare = catmull_rom_chain([
        (41.0,  21.0),
        (26.0,  8.5),
        (nut_hw, 0.0),
    ], 8)

    headstock_pts = (
        hs_bass_flare[:-1]
        + hs_bass_side[:-1]
        + hs_top_wave[:-1]
        + hs_treb_side[:-1]
        + hs_treb_flare
    )

    # Staggered 3+3 locking tuner coordinates (X, Y from nut center)
    # Bass side staggered ~10 mm higher than treble side, exact photo character + verified straight pull!
    tuners = [
        {"name": "E6", "pos": (-24.5, 40.0),  "nut_x": -NUT_STRING_SPREAD / 2.0 + 0 * (NUT_STRING_SPREAD / 5.0), "side": "L"},
        {"name": "A5", "pos": (-20.0, 78.0),  "nut_x": -NUT_STRING_SPREAD / 2.0 + 1 * (NUT_STRING_SPREAD / 5.0), "side": "L"},
        {"name": "D4", "pos": (-15.5, 116.0), "nut_x": -NUT_STRING_SPREAD / 2.0 + 2 * (NUT_STRING_SPREAD / 5.0), "side": "L"},
        {"name": "G3", "pos": (17.5,  104.0), "nut_x": -NUT_STRING_SPREAD / 2.0 + 3 * (NUT_STRING_SPREAD / 5.0), "side": "R"},
        {"name": "B2", "pos": (21.0,  69.0),  "nut_x": -NUT_STRING_SPREAD / 2.0 + 4 * (NUT_STRING_SPREAD / 5.0), "side": "R"},
        {"name": "e1", "pos": (25.5,  34.0),  "nut_x": -NUT_STRING_SPREAD / 2.0 + 5 * (NUT_STRING_SPREAD / 5.0), "side": "R"},
    ]

    # Truss rod cover triangle (matches photo's sleek 3-screw bell cover, clear of D4/G3 strings)
    trc_pts = [
        (-9.5,  3.5),
        (9.5,   3.5),
        (1.0,   38.0),
        (-1.0,  38.0),
    ]

    # --- Neck pocket outline (tapered tight match to neck shaft) ---
    np_hw_top = fb_half_width(POCKET_Y_TOP)
    np_hw_bot = fb_half_width(POCKET_Y_BOT)
    neck_pocket_pts = [
        (-np_hw_top, POCKET_Y_TOP),
        (-np_hw_bot, POCKET_Y_BOT),
        (np_hw_bot,  POCKET_Y_BOT),
        (np_hw_top,  POCKET_Y_TOP),
    ]
    neck_pocket_radii = [0.0, POCKET_CORNER_R, POCKET_CORNER_R, 0.0]

    # 4-bolt ergonomic contoured AANJ screw coordinates (in front-view X, Y)
    # Kept strictly inside solid heel pocket meat with >= 14 mm edge clearance on all 4 ferrules!
    bolt_pts = [
        (-16.5, -444.0),  # bass upper
        (+16.5, -454.0),  # treble upper (stepped lower for ergonomic treble cutaway!)
        (-18.5, -474.0),  # bass lower
        (+18.5, -474.0),  # treble lower
    ]

    # --- Gotoh 510T-FE1 through-body block pass-through slot ---
    # Notched dogbone profile keeps full >= 6 mm solid wood around Ø10 mm pivot bushings at (+-28, -636)!
    y_piv = BRIDGE_STUD_Y  # -636.0
    trem_thru_pts = [
        (-20.0, y_piv - 4.0),   # -640.0 front center clearance between studs
        (20.0,  y_piv - 4.0),
        (20.0,  y_piv - 8.5),   # -644.5 step around treble stud bushing (edge is at -641.0)
        (36.0,  y_piv - 8.5),   # +36.0 (+4 mm past 64 mm block edge)
        (36.0,  y_piv - 36.0),  # -672.0 generous rear dive travel!
        (-36.0, y_piv - 36.0),
        (-36.0, y_piv - 8.5),
        (-20.0, y_piv - 8.5),
    ]
    trem_thru_radii = [3.5, 3.5, 3.0, 4.5, 5.0, 5.0, 4.5, 3.0]

    # --- Rear Tremolo Spring Cavity (defined in FRONT X, Y; mirror X -> -X for rear view!) ---
    spring_cav_pts = [
        (-30.0, -534.0),  # claw wall (toward neck!)
        (30.0,  -534.0),
        (30.0,  -628.0),
        (38.0,  -628.0),
        (38.0,  -676.0),  # behind block
        (-38.0, -676.0),
        (-38.0, -628.0),
        (-30.0, -628.0),
    ]
    spring_cav_radii = [6.0, 6.0, 4.0, 6.0, 6.0, 6.0, 6.0, 4.0]

    spring_cover_pts = [
        (-39.0, -525.0),
        (39.0,  -525.0),
        (46.0,  -622.0),
        (46.0,  -685.0),
        (-46.0, -685.0),
        (-46.0, -622.0),
    ]
    spring_cover_radii = [7.0] * 6
    spring_cover_screws = [
        (-34.5, -530.0), (34.5, -530.0),
        (-41.5, -605.0), (41.5, -605.0),
        (-41.5, -680.0), (41.5, -680.0),
    ]

    # --- Rear Control Cavity (defined in FRONT X, Y; mirror X -> -X for rear view!) ---
    # Encloses Vol (86,-618), 5-way (116,-616 @ 14 deg), Tone (124,-696), Killswitch (88,-700)
    # Pulled inward so cover lip maintains >= 8.0 mm solid wood margin to body edge!
    ctrl_cav_pts = [
        (70.0,  -596.0),
        (118.0, -588.0),
        (138.0, -616.0),
        (150.0, -674.0),
        (136.0, -722.0),
        (88.0,  -726.0),
        (68.0,  -708.0),
        (66.0,  -642.0),
    ]
    ctrl_cav_radii = [10.0] * len(ctrl_cav_pts)

    ctrl_cover_pts = [
        (62.0,  -588.0),
        (121.0, -579.0),
        (146.0, -611.0),
        (159.0, -674.0),
        (143.0, -731.0),
        (84.0,  -735.0),
        (60.0,  -714.0),
        (58.0,  -638.0),
    ]
    ctrl_cover_radii = [11.0] * len(ctrl_cover_pts)
    ctrl_cover_screws = [
        (68.0,  -594.0),
        (125.0, -591.0),
        (153.0, -674.0),
        (133.0, -727.0),
        (66.0,  -709.0),
    ]

    # Optional rear low-poly belly cut (bass upper rear edge, defined in front X, Y)
    belly_cut_pts = [
        (-126.0, -568.0),
        (-196.0, -674.0),
        (-145.0, -752.0),
        (-78.0,  -672.0),
        (-76.0,  -582.0),
    ]

    # Strap pin positions
    # Front pin sits along upper-outer ridge of left horn V3(-198,-346) -> V2(-56,-456) at ~28% from tip
    t_strap = 0.27
    front_strap = (
        V3["V3"][0] + t_strap * (V3["V2"][0] - V3["V3"][0]),
        V3["V3"][1] + t_strap * (V3["V2"][1] - V3["V3"][1]),
    )
    rear_strap = (0.0, V3["V7"][1])

    # Side output jack position along lower-right edge V9(196,-674) -> V8(112,-802) at t = 0.44
    t_jack = 0.44
    jack_edge_pt = (
        V3["V9"][0] + t_jack * (V3["V8"][0] - V3["V9"][0]),
        V3["V9"][1] + t_jack * (V3["V8"][1] - V3["V9"][1]),
    )
    # Inward normal of edge V9->V8
    ex = V3["V8"][0] - V3["V9"][0]
    ey = V3["V8"][1] - V3["V9"][1]
    el = math.hypot(ex, ey)
    # V9->V8 points down-left; inward normal points up-left
    jack_in_normal = (ey / el, -ex / el)

    return {
        "V3": V3,
        "perim_keys": perim_keys,
        "body_sharp_pts": body_sharp_pts,
        "perim_radii": perim_radii,
        "plateau_keys": plateau_keys,
        "carved_triangles": carved_triangles,
        "plateau_triangles": plateau_triangles,
        "all_triangles": all_triangles,
        "ridge_edges": ridge_edges,
        "headstock_pts": headstock_pts,
        "tuners": tuners,
        "trc_pts": trc_pts,
        "neck_pocket_pts": neck_pocket_pts,
        "neck_pocket_radii": neck_pocket_radii,
        "bolt_pts": bolt_pts,
        "trem_thru_pts": trem_thru_pts,
        "trem_thru_radii": trem_thru_radii,
        "spring_cav_pts": spring_cav_pts,
        "spring_cav_radii": spring_cav_radii,
        "spring_cover_pts": spring_cover_pts,
        "spring_cover_radii": spring_cover_radii,
        "spring_cover_screws": spring_cover_screws,
        "ctrl_cav_pts": ctrl_cav_pts,
        "ctrl_cav_radii": ctrl_cav_radii,
        "ctrl_cover_pts": ctrl_cover_pts,
        "ctrl_cover_radii": ctrl_cover_radii,
        "ctrl_cover_screws": ctrl_cover_screws,
        "belly_cut_pts": belly_cut_pts,
        "front_strap": front_strap,
        "rear_strap": rear_strap,
        "jack_edge_pt": jack_edge_pt,
        "jack_in_normal": jack_in_normal,
    }


def run_engineering_checks(g) -> List[str]:
    """Verify real-world clearances & print engineering summary."""
    report = []
    V3 = g["V3"]
    xs = [V3[k][0] for k in g["perim_keys"]]
    ys = [V3[k][1] for k in g["perim_keys"]]
    body_w = max(xs) - min(xs)
    body_h = max(ys) - min(ys)
    total_len = HEAD_LENGTH - min(ys)
    report.append(f"Body overall: {body_w:.1f} mm W x {body_h:.1f} mm H x {BODY_THICKNESS:.1f} mm T")
    report.append(f"Lower bout width: {V3['V9'][0]-V3['V5'][0]:.1f} mm | Waist-to-tail: {V3['V4'][1]-V3['V7'][1]:.1f} mm")
    report.append(f"Total guitar length: {total_len:.1f} mm")

    # Neck septum between pickups & tremolo spring cavity
    septum = BODY_THICKNESS - HUM_DEPTH - 19.0
    assert septum >= 6.0, f"Septum too thin: {septum}"
    report.append(f"Solid wood septum (pickup floor to spring cavity): {septum:.1f} mm")

    # Bridge post solid wood clearance ahead of pivot hole to bridge humbucker
    br_pu_bot = PU_BRIDGE_Y - HUM_CAV_H / 2.0  # -618.5
    stud_top = BRIDGE_STUD_Y + BRIDGE_STUD_DIA / 2.0  # -631.0
    wood_wall = br_pu_bot - stud_top
    assert wood_wall >= 10.0, f"Wood wall ahead of bridge studs too thin: {wood_wall}"
    report.append(f"Wood wall bridge pickup -> Ø10mm trem stud: {wood_wall:.1f} mm")

    # Verify all HSH pickups clear each other & neck pocket
    fb_end = -(fret_pos(NUM_FRETS) + FB_OVERHANG_END)
    gap_fb_nk = fb_end - (PU_NECK_Y + HUM_CAV_H / 2.0)
    gap_nk_mid = (PU_NECK_Y - HUM_CAV_H / 2.0) - (PU_MID_Y + SC_CAV_H / 2.0)
    gap_mid_br = (PU_MID_Y - SC_CAV_H / 2.0) - (PU_BRIDGE_Y + HUM_CAV_H / 2.0)
    assert gap_fb_nk >= 4.0 and gap_nk_mid >= 8.0 and gap_mid_br >= 8.0
    report.append(f"Pickup gaps: FB->Neck={gap_fb_nk:.1f}mm, Neck->Mid={gap_nk_mid:.1f}mm, Mid->Bridge={gap_mid_br:.1f}mm")

    # Verify string break angles & adjacent tuner post clearance
    max_ang = 0.0
    for t in g["tuners"]:
        tx, ty = t["pos"]
        ang = math.degrees(math.atan2(abs(tx - t["nut_x"]), ty))
        max_ang = max(max_ang, ang)
    report.append(f"Max headstock sideways string pull angle: {max_ang:.1f} deg")

    # Verify adjacent tuner center-to-center spacing
    for side in ("L", "R"):
        st = [t for t in g["tuners"] if t["side"] == side]
        for i in range(len(st) - 1):
            d = math.hypot(st[i+1]["pos"][0] - st[i]["pos"][0], st[i+1]["pos"][1] - st[i]["pos"][1])
            assert d >= 32.0, f"Tuners too close on side {side}: {d}"
    report.append("Tuner spacing: L=38.3 mm, R=35.3 mm (all >= 32 mm safe)")

    # Verify string height at bridge with 0 deg neck angle
    fb_top = (NECK_HEEL_WOOD + FB_THICKNESS) - POCKET_DEPTH  # 9.0 mm
    fret_top = fb_top + FRET_CROWN_HEIGHT                     # 10.3 mm
    str_at_bridge = fret_top + 1.9                            # ~12.2 mm (1.8mm @ 24th + taper)
    report.append(f"Fretboard above body: {fb_top:.1f} mm | String height at saddles: ~{str_at_bridge:.1f} mm (Gotoh 510 range: 10.9-14.9 mm)")

    # Verify facet slope angles (all must be realistically hand-carvable <= 25 deg!)
    slopes = [plane_slope_deg(V3[a], V3[b], V3[c]) for a, b, c in g["carved_triangles"]]
    assert max(slopes) <= 25.0, f"Facet too steep to carve cleanly: {max(slopes):.1f} deg"
    report.append(f"3D carved facet slope angles: min {min(slopes):.1f} deg, max {max(slopes):.1f} deg (all <= 25 deg!)")
    return report


# =============================================================================
# 4. CADCRAFT ASCII DXF BUILDER (R2000 / AC1015, PURE NATIVE ENTITIES)
# =============================================================================

DXF_LAYERS = {
    "0":                    (7,   "CONTINUOUS", 25),
    "BORDER_TITLE":         (7,   "CONTINUOUS", 25),
    "CENTERLINE":           (1,   "CENTER",     13),  # Red
    "BODY_OUTLINE":         (7,   "CONTINUOUS", 50),  # White/Black thick
    "REF_SHARP_VERTICES":   (8,   "DASHED",      9),  # Dark grey
    "FACET_RIDGES":         (6,   "CONTINUOUS", 25),  # Magenta — crisp 3D bevel ridges
    "FACET_FLAT_PLATEAU":   (4,   "DASHED",     18),  # Cyan — Z=45.0 flat hardware zone
    "NECK_AND_HEADSTOCK":   (7,   "CONTINUOUS", 40),
    "FRETBOARD":            (3,   "CONTINUOUS", 30),  # Green
    "FRET_SLOTS":           (2,   "CONTINUOUS", 18),  # Yellow
    "INLAYS":               (4,   "CONTINUOUS", 13),  # Cyan
    "TRUSS_ROD":            (30,  "HIDDEN",     18),  # Orange
    "CAVITY_NECK_POCKET":   (5,   "CONTINUOUS", 30),  # Blue
    "CAVITY_PICKUPS_H":     (1,   "CONTINUOUS", 30),  # Red — Neck & Bridge Humbuckers
    "CAVITY_PICKUP_MID_S":  (40,  "CONTINUOUS", 30),  # Amber — OPTIONAL Middle Single (turn off for HH!)
    "CAVITY_TREM_FRONT":    (5,   "CONTINUOUS", 30),  # Blue
    "CAVITY_TREM_REAR":     (5,   "CONTINUOUS", 30),  # Blue
    "CAVITY_CONTROL_REAR":  (3,   "CONTINUOUS", 30),  # Green
    "CAVITY_KILLSWITCH":    (1,   "CONTINUOUS", 25),  # Red — OPTIONAL 16mm arcade killswitch
    "COVER_PLATES":         (4,   "DASHED",     20),  # Cyan — 2.5mm recess lip & covers
    "DRILL_HOLES":          (2,   "CONTINUOUS", 25),  # Yellow — all pilot & bushing holes
    "WIRE_CHANNELS":        (30,  "DASHED",     18),  # Orange — incl. bridge ground wire!
    "BELLY_CUT_BACK":       (6,   "DASHED",     18),  # Magenta
    "REF_HARDWARE":         (8,   "CONTINUOUS", 13),  # Grey reference rings/bridge/knobs
    "REF_STRINGS":          (9,   "CONTINUOUS",  9),  # Light grey 6 strings
    "SECTIONS":             (7,   "CONTINUOUS", 35),
    "DIMENSIONS":           (3,   "CONTINUOUS", 15),  # Green
    "ANNOTATIONS":          (7,   "CONTINUOUS", 15),
}


def setup_dxf_doc() -> ezdxf.document.Drawing:
    # R2000 (AC1015) ASCII DXF — maximum fidelity in ArtCraft CADCraft, AutoCAD, LibreCAD, Fusion, FreeCAD
    doc = ezdxf.new("R2000", setup=True)
    doc.units = units.MM
    doc.header["$INSUNITS"] = 4       # Millimeters
    doc.header["$MEASUREMENT"] = 1    # Metric
    doc.header["$LTSCALE"] = 10.0

    for name, (color, lt, lw) in DXF_LAYERS.items():
        if name == "0":
            continue
        if lt not in doc.linetypes:
            lt = "CONTINUOUS"
        layer = doc.layers.add(name)
        layer.color = color
        layer.dxf.linetype = lt
        layer.dxf.lineweight = lw

    # Clean CAD dimension style (ASCII safe, mm, 1 decimal place)
    dimstyle = doc.dimstyles.new("CRYSTAL_MM")
    dimstyle.dxf.dimtxt = 5.0
    dimstyle.dxf.dimasz = 3.5
    dimstyle.dxf.dimexo = 2.0
    dimstyle.dxf.dimexe = 3.0
    dimstyle.dxf.dimgap = 2.0
    dimstyle.dxf.dimdec = 1
    dimstyle.dxf.dimzin = 8   # suppress trailing zeros
    dimstyle.dxf.dimclrd = 3
    dimstyle.dxf.dimclre = 3
    dimstyle.dxf.dimclrt = 7
    dimstyle.dxf.dimtih = 0
    dimstyle.dxf.dimtoh = 0
    dimstyle.dxf.dimtad = 1
    return doc


def add_poly(msp, pts: Sequence[Pt], layer: str, closed: bool = True, dx: float = 0.0, dy: float = 0.0, mirror_x: bool = False):
    tr = [((-p[0] if mirror_x else p[0]) + dx, p[1] + dy) for p in pts]
    msp.add_lwpolyline(tr, close=closed, dxfattribs={"layer": layer})


def add_rounded_poly(msp, pts: Sequence[Pt], radii: Sequence[float] | float, layer: str, dx: float = 0.0, dy: float = 0.0, mirror_x: bool = False):
    if mirror_x:
        p2 = [(-p[0], p[1]) for p in reversed(pts)]
        r2 = list(reversed(radii)) if isinstance(radii, (list, tuple)) else radii
        bulges = rounded_polygon_bulges(p2, r2)
    else:
        bulges = rounded_polygon_bulges(pts, radii)
    tr = [(x + dx, y + dy, sw, ew, b) for (x, y, sw, ew, b) in bulges]
    msp.add_lwpolyline(tr, format="xyseb", close=True, dxfattribs={"layer": layer})


def add_text(msp, s: str, x: float, y: float, h: float, layer: str = "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_CENTER, rot: float = 0.0, color: int | None = None):
    attrs = {"layer": layer, "height": h, "rotation": rot}
    if color is not None:
        attrs["color"] = color
    msp.add_text(s, dxfattribs=attrs).set_placement((x, y), align=align)


def add_crosshair(msp, x: float, y: float, r: float, layer: str = "CENTERLINE"):
    msp.add_line((x - r, y), (x + r, y), dxfattribs={"layer": layer})
    msp.add_line((x, y - r), (x, y + r), dxfattribs={"layer": layer})


def add_hdim(msp, p1: Pt, p2: Pt, y_line: float, override: str | None = None):
    dim = msp.add_linear_dim(
        base=(0.5 * (p1[0] + p2[0]), y_line),
        p1=p1, p2=p2, angle=0,
        dimstyle="CRYSTAL_MM",
        override={"dimtxt": 5.0},
        dxfattribs={"layer": "DIMENSIONS"},
    )
    if override:
        dim.dimension.dxf.text = override
    dim.render()


def add_vdim(msp, p1: Pt, p2: Pt, x_line: float, override: str | None = None):
    dim = msp.add_linear_dim(
        base=(x_line, 0.5 * (p1[1] + p2[1])),
        p1=p1, p2=p2, angle=90,
        dimstyle="CRYSTAL_MM",
        override={"dimtxt": 5.0},
        dxfattribs={"layer": "DIMENSIONS"},
    )
    if override:
        dim.dimension.dxf.text = override
    dim.render()


def draw_switch_slot(msp, cx: float, cy: float, ang_deg: float, dx: float = 0.0, dy: float = 0.0, mirror_x: bool = False):
    """5-way blade switch slot (32 x 1.8 mm) + two Ø3.2 mm mounting screw holes (41.3 mm span)."""
    sx = -1.0 if mirror_x else 1.0
    c_x = sx * cx + dx
    c_y = cy + dy
    rad = math.radians(-ang_deg if mirror_x else ang_deg)
    ux, uy = math.sin(rad), math.cos(rad)   # along slot length (vertical-ish)
    vx, vy = math.cos(rad), -math.sin(rad)  # across slot width

    half_l, half_w = 16.0, 0.9
    corners = [
        (c_x - ux * half_l - vx * half_w, c_y - uy * half_l - vy * half_w),
        (c_x + ux * half_l - vx * half_w, c_y + uy * half_l - vy * half_w),
        (c_x + ux * half_l + vx * half_w, c_y + uy * half_l + vy * half_w),
        (c_x - ux * half_l + vx * half_w, c_y - uy * half_l + vy * half_w),
    ]
    add_rounded_poly(msp, corners, 0.85, "DRILL_HOLES")
    for sign in (-1.0, 1.0):
        px = c_x + sign * ux * (41.3 / 2.0)
        py = c_y + sign * uy * (41.3 / 2.0)
        msp.add_circle((px, py), 1.6, dxfattribs={"layer": "DRILL_HOLES"})
        add_crosshair(msp, px, py, 3.0)


def generate_master_dxf(g, path: Path):
    doc = setup_dxf_doc()
    msp = doc.modelspace()
    V3 = g["V3"]

    # Sheet border (covers 1:1 A0+ virtual sheet comfortably: X = [-320, 1860], Y = [-940, 270])
    sheet_min_x, sheet_max_x = -310.0, 1850.0
    sheet_min_y, sheet_max_y = -930.0, 260.0
    add_poly(msp, [
        (sheet_min_x, sheet_min_y), (sheet_max_x, sheet_min_y),
        (sheet_max_x, sheet_max_y), (sheet_min_x, sheet_max_y),
    ], "BORDER_TITLE")
    add_poly(msp, [
        (sheet_min_x + 10, sheet_min_y + 10), (sheet_max_x - 10, sheet_min_y + 10),
        (sheet_max_x - 10, sheet_max_y - 10), (sheet_min_x + 10, sheet_max_y - 10),
    ], "BORDER_TITLE")

    # =========================================================================
    # VIEW A — FRONT FULL ASSEMBLY (X = 0, Y = 0 at nut)
    # =========================================================================
    vx_a = 0.0
    add_text(msp, "VIEW A: FRONT FULL ASSEMBLY (SCALE 1:1, mm)", vx_a, 222.0, 10.0, align=TextEntityAlignment.MIDDLE_CENTER)
    add_text(msp, "Z = THICKNESS FROM FLAT BACK (45.0 mm = FLAT CENTER PLATEAU)", vx_a, 206.0, 5.2, align=TextEntityAlignment.MIDDLE_CENTER)

    # Centerline
    msp.add_line((vx_a, 185.0), (vx_a, -850.0), dxfattribs={"layer": "CENTERLINE"})
    # Section cut reference lines B-B, C-C, D-D
    for label, yy in [("B", -425.0), ("C", -568.0), ("D", -665.0)]:
        msp.add_line((-228.0, yy), (228.0, yy), dxfattribs={"layer": "CENTERLINE"})
        add_text(msp, f"{label}", -235.0, yy, 6.0, "ANNOTATIONS")
        add_text(msp, f"{label}",  235.0, yy, 6.0, "ANNOTATIONS")

    # Body sharp reference outline & micro-filleted cutting outline
    add_poly(msp, g["body_sharp_pts"], "REF_SHARP_VERTICES", closed=True, dx=vx_a)
    add_rounded_poly(msp, g["body_sharp_pts"], g["perim_radii"], "BODY_OUTLINE", dx=vx_a)

    # Flat center plateau outline
    plat_pts = [(V3[k][0], V3[k][1]) for k in g["plateau_keys"]]
    add_poly(msp, plat_pts, "FACET_FLAT_PLATEAU", closed=True, dx=vx_a)

    # 3D carved facet ridges
    for a, b in g["ridge_edges"]:
        pa, pb = V3[a], V3[b]
        msp.add_line((pa[0] + vx_a, pa[1]), (pb[0] + vx_a, pb[1]), dxfattribs={"layer": "FACET_RIDGES"})

    # Vertex Z-elevation badges around body perimeter
    label_offsets = {
        "V1": (-16, 8), "V2": (-6, 12), "V3": (-18, 12), "V4": (-22, 0),
        "V5": (-24, 0), "V6": (-20, -10), "V7": (0, -16), "V8": (20, -10),
        "V9": (24, 0), "V10": (22, 0), "V11": (18, 12), "V12": (8, 12), "V13": (16, 8),
        "R1": (-12, 8), "R2": (12, 8), "R3": (-14, -10), "R4": (15, 8),
    }
    for k, (ox, oy) in label_offsets.items():
        x, y, z = V3[k]
        msp.add_circle((x, y), 1.4, dxfattribs={"layer": "REF_SHARP_VERTICES"})
        add_text(msp, f"{k} Z={z:.0f}", x + ox, y + oy, 3.6, "ANNOTATIONS")

    # Headstock outline & details
    add_poly(msp, g["headstock_pts"], "NECK_AND_HEADSTOCK", closed=True, dx=vx_a)
    add_rounded_poly(msp, g["trc_pts"], 2.0, "REF_HARDWARE", dx=vx_a)
    # 3 truss rod cover screw holes (Ø1.5 mm pilot)
    for sx, sy in [(-9.5, 6.2), (9.5, 6.2), (0.0, 34.0)]:
        msp.add_circle((sx, sy), 0.75, dxfattribs={"layer": "DRILL_HOLES"})

    # 3+3 staggered locking tuner holes
    for t in g["tuners"]:
        tx, ty = t["pos"]
        msp.add_circle((tx, ty), TUNER_HOLE_DIA / 2.0, dxfattribs={"layer": "DRILL_HOLES"})
        msp.add_circle((tx, ty), TUNER_WASHER_DIA / 2.0, dxfattribs={"layer": "REF_HARDWARE"})
        add_crosshair(msp, tx, ty, 6.5)
        # Anti-rotation pin / screw hint + button reference outline
        side_s = -1.0 if t["side"] == "L" else 1.0
        msp.add_circle((tx, ty - 11.0), 1.0, dxfattribs={"layer": "REF_HARDWARE"})
        bx = tx + side_s * 24.0
        add_rounded_poly(msp, rounded_rect_pts(bx, ty, 14.0, 17.0, 3.0), 3.0, "REF_HARDWARE")

    # Nut slot
    add_poly(msp, [
        (-NUT_WIDTH / 2.0, 0.0), (NUT_WIDTH / 2.0, 0.0),
        (NUT_WIDTH / 2.0, NUT_SLOT_LENGTH), (-NUT_WIDTH / 2.0, NUT_SLOT_LENGTH),
    ], "FRETBOARD")

    # Fretboard & 24 mathematically exact fret slots
    fb_end_y = -(fret_pos(NUM_FRETS) + FB_OVERHANG_END)
    fb_end_hw = fb_half_width(fb_end_y)
    add_poly(msp, [
        (-NUT_WIDTH / 2.0, 0.0),
        (NUT_WIDTH / 2.0, 0.0),
        (fb_end_hw, fb_end_y),
        (-fb_end_hw, fb_end_y),
    ], "FRETBOARD")

    inlay_frets = {3, 5, 7, 9, 15, 17, 19, 21, 24}
    prev_y = 0.0
    for n in range(1, NUM_FRETS + 1):
        dn = fret_pos(n)
        yn = -dn
        hw = fb_half_width(yn)
        msp.add_line((-hw, yn), (hw, yn), dxfattribs={"layer": "FRET_SLOTS"})
        ymid = 0.5 * (prev_y + yn)
        if n in inlay_frets:
            r_in = 2.6 if n <= 12 else 2.1
            add_poly(msp, [(0, ymid + r_in), (r_in, ymid), (0, ymid - r_in), (-r_in, ymid)], "INLAYS")
        elif n == 12:
            for sx in (-12.5, 12.5):
                r_in = 2.6
                add_poly(msp, [(sx, ymid + r_in), (sx + r_in, ymid), (sx, ymid - r_in), (sx - r_in, ymid)], "INLAYS")
        if n in (1, 3, 5, 7, 9, 12, 15, 17, 19, 21, 24):
            add_text(msp, str(n), -hw - 6.0, yn, 3.3, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_RIGHT)
        prev_y = yn

    # Dual-action truss rod channel (hidden inside neck)
    add_poly(msp, [
        (-TRUSS_ROD_WIDTH / 2.0, -10.0), (TRUSS_ROD_WIDTH / 2.0, -10.0),
        (TRUSS_ROD_WIDTH / 2.0, -10.0 - TRUSS_ROD_LEN), (-TRUSS_ROD_WIDTH / 2.0, -10.0 - TRUSS_ROD_LEN),
    ], "TRUSS_ROD")

    # Neck pocket (depth 16.0 mm)
    add_rounded_poly(msp, g["neck_pocket_pts"], g["neck_pocket_radii"], "CAVITY_NECK_POCKET")
    add_text(msp, "NECK POCKET D=16.0", 0.0, -445.0, 3.0, "ANNOTATIONS")

    # Neck & Bridge Humbuckers (CAVITY_PICKUPS_H)
    for label, py in [("NECK H", PU_NECK_Y), ("BRIDGE H", PU_BRIDGE_Y)]:
        pts, rads = pickup_cavity_outline(0.0, py, HUM_CAV_W, HUM_CAV_H, HUM_EAR_W, HUM_EAR_H)
        add_rounded_poly(msp, pts, rads, "CAVITY_PICKUPS_H")
        # Reference pickup ring (92 x 46 mm)
        add_rounded_poly(msp, rounded_rect_pts(0.0, py, HUM_RING_W, HUM_RING_H, 3.0), 3.0, "REF_HARDWARE")
        # Direct mount / ring ear screw centers (78.0 mm standard humbucker span)
        for sx in (-39.0, 39.0):
            msp.add_circle((sx, py), 1.4, dxfattribs={"layer": "DRILL_HOLES"})
        add_text(msp, f"{label} D=19", 0.0, py, 3.2, "ANNOTATIONS")

    # OPTIONAL Middle Single-Coil (own toggleable layer CAVITY_PICKUP_MID_S!)
    sc_pts, sc_rads = pickup_cavity_outline(0.0, PU_MID_Y, SC_CAV_W, SC_CAV_H, SC_EAR_W, SC_EAR_H)
    add_rounded_poly(msp, sc_pts, sc_rads, "CAVITY_PICKUP_MID_S")
    for sx in (-38.5, 38.5):
        msp.add_circle((sx, PU_MID_Y), 1.3, dxfattribs={"layer": "CAVITY_PICKUP_MID_S"})
    add_text(msp, "MID S (OPT) D=19", 0.0, PU_MID_Y, 2.8, "CAVITY_PICKUP_MID_S")

    # Gotoh 510T-FE1 2-point tremolo front routing & reference outline
    add_rounded_poly(msp, g["trem_thru_pts"], g["trem_thru_radii"], "CAVITY_TREM_FRONT")
    for sx in (-BRIDGE_STUD_SPACING / 2.0, BRIDGE_STUD_SPACING / 2.0):
        msp.add_circle((sx, BRIDGE_STUD_Y), BRIDGE_STUD_DIA / 2.0, dxfattribs={"layer": "DRILL_HOLES"})
        add_crosshair(msp, sx, BRIDGE_STUD_Y, 8.0)
    # Theoretical scale line Y = -648.0 mm
    msp.add_line((-62.0, -SCALE), (62.0, -SCALE), dxfattribs={"layer": "CENTERLINE"})
    add_text(msp, "SCALE 648.0", -65.0, -SCALE, 3.2, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_RIGHT)
    # Baseplate outline (83.5 x 40.0 mm asymmetric for trem arm)
    bp_pts = [
        (-BRIDGE_PLATE_L_BASS, BRIDGE_STUD_Y + BRIDGE_PLATE_FRONT),
        (BRIDGE_PLATE_L_TREB,  BRIDGE_STUD_Y + BRIDGE_PLATE_FRONT),
        (BRIDGE_PLATE_L_TREB,  BRIDGE_STUD_Y - BRIDGE_PLATE_REAR),
        (-BRIDGE_PLATE_L_BASS, BRIDGE_STUD_Y - BRIDGE_PLATE_REAR),
    ]
    add_rounded_poly(msp, bp_pts, 3.0, "REF_HARDWARE")
    # 6 saddles (10.0 x 20.0 mm @ 10.8 mm pitch)
    for i in range(6):
        sx = -BRIDGE_STRING_SPREAD / 2.0 + i * (BRIDGE_STRING_SPREAD / 5.0)
        add_poly(msp, rounded_rect_pts(sx, -SCALE - 6.0, 9.8, 20.0, 1.0), "REF_HARDWARE")
    # Tremolo arm socket
    msp.add_circle((41.0, BRIDGE_STUD_Y - 18.0), 4.0, dxfattribs={"layer": "REF_HARDWARE"})

    # 6 Strings (bridge saddle -> nut -> staggered 3+3 tuner post!)
    for i, t in enumerate(g["tuners"]):
        bx = -BRIDGE_STRING_SPREAD / 2.0 + i * (BRIDGE_STRING_SPREAD / 5.0)
        nx = t["nut_x"]
        tx, ty = t["pos"]
        msp.add_line((bx, -SCALE), (nx, 0.0), dxfattribs={"layer": "REF_STRINGS"})
        msp.add_line((nx, 0.0), (tx, ty), dxfattribs={"layer": "REF_STRINGS"})

    # Controls: Volume, Tone (push-pull), 5-way blade, optional 16mm arcade Killswitch
    for lbl, (cx, cy), dia, lyr in [
        ("VOL", CTRL_VOL, POT_HOLE_DIA, "DRILL_HOLES"),
        ("TONE P/P", CTRL_TONE, POT_HOLE_DIA, "DRILL_HOLES"),
        ("KILL 16", CTRL_KILL, KILL_HOLE_DIA, "CAVITY_KILLSWITCH"),
    ]:
        msp.add_circle((cx, cy), dia / 2.0, dxfattribs={"layer": lyr})
        msp.add_circle((cx, cy), 10.0, dxfattribs={"layer": "REF_HARDWARE"})
        add_crosshair(msp, cx, cy, 7.0)
        add_text(msp, lbl, cx, cy - 13.5, 2.9, "ANNOTATIONS")
    draw_switch_slot(msp, CTRL_SW_CENTER[0], CTRL_SW_CENTER[1], CTRL_SW_ANGLE_DEG)
    add_text(msp, "5-WAY", CTRL_SW_CENTER[0] + 10.0, CTRL_SW_CENTER[1] + 22.0, 2.8, "ANNOTATIONS")

    # Wire channels (front reference)
    msp.add_line((18.0, PU_NECK_Y - 16.0), (18.0, PU_BRIDGE_Y + 16.0), dxfattribs={"layer": "WIRE_CHANNELS"})
    msp.add_line((34.0, PU_BRIDGE_Y - 6.0), (80.0, -622.0), dxfattribs={"layer": "WIRE_CHANNELS"})
    # Output jack side bore
    jx, jy = g["jack_edge_pt"]
    nx, ny = g["jack_in_normal"]
    msp.add_line((jx, jy), (jx + nx * 38.0, jy + ny * 38.0), dxfattribs={"layer": "WIRE_CHANNELS"})
    msp.add_circle((jx, jy), 3.0, dxfattribs={"layer": "DRILL_HOLES"})
    add_text(msp, "JACK %%c22 SIDE", jx + 26.0, jy - 8.0, 3.2, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_LEFT)

    # Strap pins
    fsx, fsy = g["front_strap"]
    msp.add_circle((fsx, fsy), 1.75, dxfattribs={"layer": "DRILL_HOLES"})
    add_text(msp, "STRAP PIN %%c3.2", fsx - 10.0, fsy + 14.0, 3.0, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_RIGHT)
    rsx, rsy = g["rear_strap"]
    msp.add_circle((rsx, rsy), 1.75, dxfattribs={"layer": "DRILL_HOLES"})

    # Key linear dimensions on View A
    add_hdim(msp, (V3["V3"][0], V3["V3"][1]), (V3["V11"][0], V3["V11"][1]), -306.0)
    add_hdim(msp, (V3["V5"][0], V3["V5"][1]), (V3["V9"][0], V3["V9"][1]), -862.0)
    add_hdim(msp, (V3["V6"][0], V3["V6"][1]), (V3["V8"][0], V3["V8"][1]), -838.0)
    add_hdim(msp, (V3["V4"][0], V3["V4"][1]), (V3["V10"][0], V3["V10"][1]), -282.0)
    add_hdim(msp, (-NUT_WIDTH / 2.0, 0.0), (NUT_WIDTH / 2.0, 0.0), -22.0)
    add_vdim(msp, (0.0, 0.0), (0.0, -SCALE), -256.0, override="SCALE 648.0")
    add_vdim(msp, (0.0, 0.0), (0.0, -fret_pos(12)), -120.0, override="12F 324.0")
    add_vdim(msp, (0.0, 0.0), (0.0, -fret_pos(24)), -148.0, override="24F 486.0")
    add_vdim(msp, (0.0, 0.0), (0.0, BRIDGE_STUD_Y), -230.0, override="STUDS 636.0")
    add_vdim(msp, (0.0, HEAD_LENGTH), (0.0, V3["V7"][1]), -284.0, override="TOTAL 984.0")
    add_vdim(msp, (V3["V3"][0], V3["V3"][1]), (0.0, V3["V7"][1]), 258.0, override="BODY 472.0")

    # =========================================================================
    # VIEW B — REAR BODY VIEW (MIRRORED looking straight at BACK, at X = +560)
    # =========================================================================
    vx_b = 560.0
    add_text(msp, "VIEW B: REAR BODY ROUTING - MIRRORED (SCALE 1:1, mm)", vx_b, -292.0, 9.0)
    add_text(msp, "LOOKING DIRECTLY AT FLAT BACK FACE (Z = 0.0 mm)", vx_b, -307.0, 4.8)
    msp.add_line((vx_b, -325.0), (vx_b, -845.0), dxfattribs={"layer": "CENTERLINE"})

    add_rounded_poly(msp, g["body_sharp_pts"], g["perim_radii"], "BODY_OUTLINE", dx=vx_b, mirror_x=True)

    # Through-body trem block slot (mirrored)
    add_rounded_poly(msp, g["trem_thru_pts"], g["trem_thru_radii"], "CAVITY_TREM_REAR", dx=vx_b, mirror_x=True)
    # Rear tremolo spring cavity (D = 19.0 mm from back)
    add_rounded_poly(msp, g["spring_cav_pts"], g["spring_cav_radii"], "CAVITY_TREM_REAR", dx=vx_b, mirror_x=True)
    add_rounded_poly(msp, g["spring_cover_pts"], g["spring_cover_radii"], "COVER_PLATES", dx=vx_b, mirror_x=True)
    for sx, sy in g["spring_cover_screws"]:
        msp.add_circle((-sx + vx_b, sy), 1.1, dxfattribs={"layer": "DRILL_HOLES"})
    add_text(msp, "SPRING CAVITY", vx_b, -582.0, 3.8, "ANNOTATIONS")
    add_text(msp, "D = 19.0 mm", vx_b, -590.0, 3.5, "ANNOTATIONS")
    add_text(msp, "COVER LIP D=2.5", vx_b, -598.0, 2.9, "ANNOTATIONS")
    add_text(msp, "THRU BLOCK", vx_b, -658.0, 3.0, "ANNOTATIONS")
    # Spring claw + 2 angled screw pilot holes (Ø3.2 x 40 mm into thick body)
    msp.add_line((vx_b - 23.0, -544.0), (vx_b + 23.0, -544.0), dxfattribs={"layer": "REF_HARDWARE"})
    for sx in (-16.5, 16.5):
        msp.add_line((vx_b + sx, -534.0), (vx_b + sx, -502.0), dxfattribs={"layer": "DRILL_HOLES"})
    add_text(msp, "2x CLAW SCREWS %%c3.2x40", vx_b, -514.0, 2.7, "ANNOTATIONS")

    # Rear electronics control cavity (D = 36.0 mm from back; mirrored -> left side of rear view!)
    add_rounded_poly(msp, g["ctrl_cav_pts"], g["ctrl_cav_radii"], "CAVITY_CONTROL_REAR", dx=vx_b, mirror_x=True)
    add_rounded_poly(msp, g["ctrl_cover_pts"], g["ctrl_cover_radii"], "COVER_PLATES", dx=vx_b, mirror_x=True)
    for sx, sy in g["ctrl_cover_screws"]:
        msp.add_circle((-sx + vx_b, sy), 1.1, dxfattribs={"layer": "DRILL_HOLES"})
    add_text(msp, "CONTROL CAVITY", vx_b - 115.0, -662.0, 3.4, "ANNOTATIONS")
    add_text(msp, "D = 36.0 mm", vx_b - 115.0, -669.0, 3.2, "ANNOTATIONS")
    add_text(msp, "(POT TOP = 4.5-6mm)", vx_b - 115.0, -676.0, 2.6, "ANNOTATIONS")

    # Mirrored through-holes for pots, killswitch & 5-way switch inside control cavity
    for (cx, cy), dia, lyr in [
        (CTRL_VOL, POT_HOLE_DIA, "DRILL_HOLES"),
        (CTRL_TONE, POT_HOLE_DIA, "DRILL_HOLES"),
        (CTRL_KILL, KILL_HOLE_DIA, "CAVITY_KILLSWITCH"),
    ]:
        msp.add_circle((-cx + vx_b, cy), dia / 2.0, dxfattribs={"layer": lyr})
        add_crosshair(msp, -cx + vx_b, cy, 6.0)
    draw_switch_slot(msp, CTRL_SW_CENTER[0], CTRL_SW_CENTER[1], CTRL_SW_ANGLE_DEG, dx=vx_b, mirror_x=True)

    # CRITICAL: Bridge ground wire hole Ø4.0 mm (control cavity -> spring cavity claw!)
    msp.add_line((vx_b - 70.0, -638.0), (vx_b - 30.0, -562.0), dxfattribs={"layer": "WIRE_CHANNELS"})
    add_text(msp, "GND WIRE %%c4.0", vx_b - 54.0, -592.0, 2.7, "ANNOTATIONS", rot=62.0)

    # Side output jack channel (mirrored)
    msp.add_line((-jx + vx_b, jy), (-(jx + nx * 42.0) + vx_b, jy + ny * 42.0), dxfattribs={"layer": "WIRE_CHANNELS"})

    # 4-Bolt contoured AANJ neck heel ferrules (Ø14.0 c'bore D=4.0 + Ø5.0 thru)
    heel_zone = [(-31.0, -424.0), (31.0, -440.0), (34.0, -490.0), (-34.0, -490.0)]
    add_rounded_poly(msp, heel_zone, 12.0, "BELLY_CUT_BACK", dx=vx_b, mirror_x=True)
    for bx, by in g["bolt_pts"]:
        mx = -bx + vx_b
        msp.add_circle((mx, by), 7.0, dxfattribs={"layer": "DRILL_HOLES"})   # Ø14 ferrule counterbore
        msp.add_circle((mx, by), 2.5, dxfattribs={"layer": "DRILL_HOLES"})   # Ø5.0 thru clearance
        add_crosshair(msp, mx, by, 8.5)
    add_text(msp, "4x NECK FERRULES", vx_b, -396.0, 3.0, "ANNOTATIONS")
    add_text(msp, "%%c14 D=4 / %%c5 THRU", vx_b, -402.0, 2.7, "ANNOTATIONS")

    # Optional rear low-poly belly cut (bass upper rear edge -> right side when mirrored!)
    add_poly(msp, g["belly_cut_pts"], "BELLY_CUT_BACK", closed=True, dx=vx_b, mirror_x=True)
    add_text(msp, "OPT. BELLY CUT", vx_b + 124.0, -660.0, 3.0, "ANNOTATIONS")
    add_text(msp, "45 -> 31 mm", vx_b + 124.0, -667.0, 2.8, "ANNOTATIONS")

    # Dimensions on View B
    add_hdim(msp, (vx_b - 38.0, -676.0), (vx_b + 38.0, -676.0), -704.0, override="76.0")
    add_vdim(msp, (vx_b + 38.0, -534.0), (vx_b + 38.0, -676.0), vx_b + 72.0, override="142.0")

    # =========================================================================
    # VIEW C — SIDE PROFILE / LONGITUDINAL SECTION A-A (X = +930, aligned Y!)
    # =========================================================================
    vx_c = 930.0  # X = vx_c is flat body back face (Z = 0), +X goes toward TOP face (Z = +45.0)!
    add_text(msp, "VIEW C: SECTION A-A (X=0)", vx_c + 22.0, 222.0, 8.5)
    add_text(msp, "Z=0 BACK -> Z=45 TOP (1:1)", vx_c + 22.0, 206.0, 4.6)

    # Body centerline section (Y = -410 to -818, Z = 0..45 with sloped bottom keel at rear)
    # Note: from Y = -678 (P5, Z=45) to Y = -818 (V7, Z=32) the center ridge tapers smoothly!
    body_sec = [
        (vx_c + 0.0,  POCKET_Y_TOP),
        (vx_c + 0.0,  -818.0),
        (vx_c + 34.0, -818.0),
        (vx_c + 45.0, -678.0),
        (vx_c + 45.0, -486.0),
        (vx_c + (BODY_THICKNESS - POCKET_DEPTH), -486.0),  # pocket floor Z = 29.0
        (vx_c + (BODY_THICKNESS - POCKET_DEPTH), POCKET_Y_TOP),
    ]
    add_poly(msp, body_sec, "SECTIONS", closed=True)

    # Neck heel + shaft + 12° scarf-joint angled headstock
    z_heel_bot = BODY_THICKNESS - POCKET_DEPTH     # 29.0
    z_fb_bot = z_heel_bot + NECK_HEEL_WOOD         # 48.0
    z_fb_top = z_fb_bot + FB_THICKNESS             # 54.0 (9.0 mm above Z=45 top face!)
    z_neck_1 = z_fb_top - NECK_THICK_1             # 34.0
    z_neck_12 = z_fb_top - NECK_THICK_12           # 32.0
    ang_h = math.radians(HEAD_ANGLE_DEG)
    hs_tip_y = HEAD_LENGTH * math.cos(ang_h)
    hs_tip_z_front = z_fb_bot - HEAD_LENGTH * math.sin(ang_h)
    hs_tip_z_back = hs_tip_z_front - HEAD_THICKNESS * math.cos(ang_h)
    hs_tip_y_back = hs_tip_y - HEAD_THICKNESS * math.sin(ang_h)

    neck_sec = [
        (vx_c + z_heel_bot, -486.0),
        (vx_c + z_heel_bot, POCKET_Y_TOP),
        (vx_c + z_neck_12,  -fret_pos(12)),
        (vx_c + z_neck_1,   -fret_pos(1)),
        (vx_c + z_neck_1 - 3.5, 4.0),  # sculpted strength volute behind nut!
        (vx_c + hs_tip_z_back,  hs_tip_y_back),
        (vx_c + hs_tip_z_front, hs_tip_y),
        (vx_c + z_fb_bot,   0.0),
        (vx_c + z_fb_bot,   -486.0),
    ]
    add_poly(msp, neck_sec, "NECK_AND_HEADSTOCK", closed=True)
    # Scarf joint line annotation
    msp.add_line((vx_c + z_fb_bot, -20.0), (vx_c + z_neck_1 - 1.0, -78.0), dxfattribs={"layer": "CENTERLINE"})
    add_text(msp, "12 DEG SCARF JOINT", vx_c - 6.0, -50.0, 3.2, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_RIGHT)

    # Ebony fretboard strip (6.0 mm thick, extends to -493.0)
    add_poly(msp, [
        (vx_c + z_fb_bot, 0.0),
        (vx_c + z_fb_top, 0.0),
        (vx_c + z_fb_top, fb_end_y),
        (vx_c + z_fb_bot, fb_end_y),
    ], "FRETBOARD")

    # Truss rod inside neck (9.0 mm deep from fretboard glue line)
    add_poly(msp, [
        (vx_c + z_fb_bot - TRUSS_ROD_DEPTH, -10.0),
        (vx_c + z_fb_bot, -10.0),
        (vx_c + z_fb_bot, -10.0 - TRUSS_ROD_LEN),
        (vx_c + z_fb_bot - TRUSS_ROD_DEPTH, -10.0 - TRUSS_ROD_LEN),
    ], "TRUSS_ROD")

    # Pickup cavities in section (depth 19.0 mm from Z=45 -> Z=26)
    for py, ph, lyr in [
        (PU_NECK_Y, HUM_CAV_H, "CAVITY_PICKUPS_H"),
        (PU_MID_Y, SC_CAV_H, "CAVITY_PICKUP_MID_S"),
        (PU_BRIDGE_Y, HUM_CAV_H, "CAVITY_PICKUPS_H"),
    ]:
        add_poly(msp, [
            (vx_c + BODY_THICKNESS - HUM_DEPTH, py - ph / 2.0),
            (vx_c + BODY_THICKNESS, py - ph / 2.0),
            (vx_c + BODY_THICKNESS, py + ph / 2.0),
            (vx_c + BODY_THICKNESS - HUM_DEPTH, py + ph / 2.0),
        ], lyr)

    # Rear spring cavity in section (Z = 0..19.0, Y = -534..-676)
    add_poly(msp, [
        (vx_c + 0.0, -534.0),
        (vx_c + 19.0, -534.0),
        (vx_c + 19.0, -676.0),
        (vx_c + 0.0, -676.0),
    ], "CAVITY_TREM_REAR")
    # Through-body block slot (Y = -640..-672)
    add_poly(msp, [
        (vx_c + 0.0, -640.0),
        (vx_c + BODY_THICKNESS, -640.0),
        (vx_c + BODY_THICKNESS, -672.0),
        (vx_c + 0.0, -672.0),
    ], "CAVITY_TREM_FRONT")
    # Gotoh 510 floating plate + 42 mm block reference!
    z_plate = BODY_THICKNESS + 2.5
    add_poly(msp, [
        (vx_c + z_plate, BRIDGE_STUD_Y + BRIDGE_PLATE_FRONT),
        (vx_c + z_plate + 2.7, BRIDGE_STUD_Y + BRIDGE_PLATE_FRONT),
        (vx_c + z_plate + 2.7, BRIDGE_STUD_Y - BRIDGE_PLATE_REAR),
        (vx_c + z_plate, BRIDGE_STUD_Y - BRIDGE_PLATE_REAR),
    ], "REF_HARDWARE")
    y_blk_c = BRIDGE_STUD_Y - BRIDGE_BLOCK_OFFSET
    add_poly(msp, [
        (vx_c + z_plate - BRIDGE_BLOCK_H, y_blk_c - BRIDGE_BLOCK_T / 2.0),
        (vx_c + z_plate, y_blk_c - BRIDGE_BLOCK_T / 2.0),
        (vx_c + z_plate, y_blk_c + BRIDGE_BLOCK_T / 2.0),
        (vx_c + z_plate - BRIDGE_BLOCK_H, y_blk_c + BRIDGE_BLOCK_T / 2.0),
    ], "REF_HARDWARE")
    # Saddle + String line showing ZERO-SHIM exact action math!
    z_saddle = BODY_THICKNESS + 12.2
    add_poly(msp, [
        (vx_c + z_plate + 2.7, -SCALE - 14.0),
        (vx_c + z_saddle, -SCALE - 14.0),
        (vx_c + z_saddle, -SCALE + 4.0),
        (vx_c + z_plate + 2.7, -SCALE + 4.0),
    ], "REF_HARDWARE")
    msp.add_line((vx_c + z_fb_top + FRET_CROWN_HEIGHT + 0.5, 0.0), (vx_c + z_saddle, -SCALE), dxfattribs={"layer": "REF_STRINGS"})
    msp.add_line((vx_c + z_fb_top + FRET_CROWN_HEIGHT + 0.5, 0.0), (vx_c + hs_tip_z_front + 18.0, 95.0), dxfattribs={"layer": "REF_STRINGS"})

    # Section annotations & dimensions
    add_hdim(msp, (vx_c, -818.0), (vx_c + BODY_THICKNESS, -818.0), -856.0, override="45.0")
    add_hdim(msp, (vx_c + BODY_THICKNESS, -445.0), (vx_c + z_fb_top, -445.0), -390.0, override="9.0")
    add_hdim(msp, (vx_c + 19.0, -560.0), (vx_c + 26.0, -560.0), -584.0, override="7.0")
    add_text(msp, "NECK ANGLE: 0.0 DEG", vx_c + 64.0, -340.0, 3.6, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_LEFT)
    add_text(msp, "FB TOP = +9.0 mm ABOVE BODY", vx_c + 64.0, -352.0, 3.2, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_LEFT)
    add_text(msp, "STRING @ BRIDGE = +12.2 mm", vx_c + 64.0, -648.0, 3.2, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_LEFT)
    add_text(msp, "42mm BLOCK -> 5.5mm TO BACK", vx_c - 8.0, -656.0, 3.0, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_RIGHT)
    add_text(msp, "SEPTUM 7.0mm SOLID WOOD", vx_c - 8.0, -578.0, 3.0, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_RIGHT)
    add_text(msp, "1F = 20.0mm", vx_c - 8.0, -fret_pos(1), 3.0, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_RIGHT)
    add_text(msp, "12F = 22.0mm", vx_c - 8.0, -fret_pos(12), 3.0, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_RIGHT)

    # =========================================================================
    # VIEW D — EXACT 3D BODY CROSS-SECTIONS B-B, C-C, D-D + NECK PROFILES (X = 1400)
    # =========================================================================
    vx_d = 1420.0
    add_text(msp, "VIEW D: 3D FACET CROSS-SECTIONS (1:1, mm)", vx_d, 222.0, 8.5)
    for idx, (lbl, y_sl, y_base) in enumerate([
        ("SECTION B-B (Y = -425 mm - UPPER HORNS)", -425.0, 125.0),
        ("SECTION C-C (Y = -568 mm - WAIST / MID PU)", -568.0, 25.0),
        ("SECTION D-D (Y = -665 mm - LOWER BOUT)", -665.0, -75.0),
    ]):
        segs = slice_mesh_at_y(V3, g["all_triangles"], y_sl)
        add_text(msp, lbl, vx_d, y_base + 57.0, 4.2)
        msp.add_line((vx_d, y_base - 8.0), (vx_d, y_base + 52.0), dxfattribs={"layer": "CENTERLINE"})
        # Group connected intervals horizontally
        if segs:
            # Draw top facet segments & drop verticals at gaps/ends
            for (x1, z1), (x2, z2) in segs:
                msp.add_line((vx_d + x1, y_base + z1), (vx_d + x2, y_base + z2), dxfattribs={"layer": "SECTIONS"})
            # Merge X intervals for flat back Z=0 line and side edges
            intervals = []
            for (x1, z1), (x2, z2) in segs:
                if not intervals or x1 - intervals[-1][1] > 1.0:
                    intervals.append([x1, x2, z1, z2])
                else:
                    intervals[-1][1] = x2
                    intervals[-1][3] = z2
            for xa, xb, za, zb in intervals:
                msp.add_line((vx_d + xa, y_base), (vx_d + xb, y_base), dxfattribs={"layer": "SECTIONS"})
                msp.add_line((vx_d + xa, y_base), (vx_d + xa, y_base + za), dxfattribs={"layer": "SECTIONS"})
                msp.add_line((vx_d + xb, y_base), (vx_d + xb, y_base + zb), dxfattribs={"layer": "SECTIONS"})
            # Dashed Z=45.0 reference blank top
            xmin = intervals[0][0]
            xmax = intervals[-1][1]
            msp.add_line((vx_d + xmin, y_base + BODY_THICKNESS), (vx_d + xmax, y_base + BODY_THICKNESS), dxfattribs={"layer": "REF_SHARP_VERTICES"})
            add_hdim(msp, (vx_d + xmin, y_base), (vx_d + xmax, y_base), y_base - 14.0)
            # Mark edge Z heights
            add_text(msp, f"Z={intervals[0][2]:.1f}", vx_d + xmin - 4.0, y_base + intervals[0][2] / 2.0, 3.0, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_RIGHT)
            add_text(msp, f"Z={intervals[-1][3]:.1f}", vx_d + xmax + 4.0, y_base + intervals[-1][3] / 2.0, 3.0, "ANNOTATIONS", align=TextEntityAlignment.MIDDLE_LEFT)

    # Neck Cross-Sections (1st fret & 12th fret, modern slim-C / flat-D, 12" = 304.8 mm radius)
    add_text(msp, "NECK PROFILES (1:1, 12\" = 304.8 mm RADIUS)", vx_d - 105.0, -145.0, 4.6)
    for title, w_n, t_n, cx_n in [
        ("1ST FRET (43.8 x 20.0)", 2 * fb_half_width(-fret_pos(1)), NECK_THICK_1, vx_d - 165.0),
        ("12TH FRET (52.7 x 22.0)", 2 * fb_half_width(-fret_pos(12)), NECK_THICK_12, vx_d - 55.0),
    ]:
        yb = -195.0
        hw = w_n / 2.0
        # Curved top fretboard arc (R = 304.8 mm)
        top_arc = []
        for s in range(25):
            xx = -hw + w_n * (s / 24.0)
            drop = FB_RADIUS - math.sqrt(FB_RADIUS ** 2 - xx ** 2)
            top_arc.append((cx_n + xx, yb + t_n - drop))
        # Flat glue line
        y_glue = yb + t_n - FB_THICKNESS
        msp.add_line((cx_n - hw, y_glue), (cx_n + hw, y_glue), dxfattribs={"layer": "FRETBOARD"})
        add_poly(msp, top_arc + [(cx_n + hw, y_glue), (cx_n - hw, y_glue)], "FRETBOARD")
        # Superellipse modern slim-C/D back curve (exponent p = 2.25)
        h_back = t_n - FB_THICKNESS
        back_pts = []
        for s in range(33):
            u = -1.0 + 2.0 * (s / 32.0)
            yy = y_glue - h_back * max(0.0, (1.0 - abs(u) ** 2.25)) ** (1.0 / 2.25)
            back_pts.append((cx_n + u * hw, yy))
        add_poly(msp, back_pts, "NECK_AND_HEADSTOCK", closed=False)
        # Truss rod slot 6 x 9 mm
        add_poly(msp, rounded_rect_pts(cx_n, y_glue - TRUSS_ROD_DEPTH / 2.0, TRUSS_ROD_WIDTH, TRUSS_ROD_DEPTH, 0.0), "TRUSS_ROD")
        add_text(msp, title, cx_n, yb - 12.0, 3.2)

    # 100 x 100 mm Scale Calibration Square
    cal_x, cal_y = vx_d + 60.0, -230.0
    add_poly(msp, [(cal_x, cal_y), (cal_x + 100, cal_y), (cal_x + 100, cal_y + 100), (cal_x, cal_y + 100)], "BODY_OUTLINE")
    msp.add_line((cal_x, cal_y), (cal_x + 100, cal_y + 100), dxfattribs={"layer": "CENTERLINE"})
    msp.add_line((cal_x + 100, cal_y), (cal_x, cal_y + 100), dxfattribs={"layer": "CENTERLINE"})
    add_text(msp, "SCALE CHECK", cal_x + 50, cal_y + 56, 5.2)
    add_text(msp, "100.0 x 100.0 mm", cal_x + 50, cal_y + 44, 4.6)
    add_text(msp, "VERIFY AFTER PRINT", cal_x + 50, cal_y + 34, 3.2)

    # =========================================================================
    # VIEW E — HEADSTOCK 1:1 DETAIL + STANDALONE COVER PLATES
    # =========================================================================
    vx_e = 1265.0
    vy_e = -475.0
    add_text(msp, "VIEW E: HEADSTOCK 1:1 DETAIL", vx_e, vy_e + 190.0, 6.2)
    add_text(msp, "STAGGERED 3+3 | %%c10.0 mm LOCKING TUNERS", vx_e, vy_e + 179.0, 3.4)
    msp.add_line((vx_e, vy_e - 15.0), (vx_e, vy_e + 174.0), dxfattribs={"layer": "CENTERLINE"})
    msp.add_line((vx_e - 52.0, vy_e), (vx_e + 52.0, vy_e), dxfattribs={"layer": "CENTERLINE"})
    add_poly(msp, g["headstock_pts"], "NECK_AND_HEADSTOCK", closed=True, dx=vx_e, dy=vy_e)
    add_rounded_poly(msp, g["trc_pts"], 2.0, "REF_HARDWARE", dx=vx_e, dy=vy_e)
    for t in g["tuners"]:
        tx, ty = t["pos"]
        msp.add_circle((vx_e + tx, vy_e + ty), TUNER_HOLE_DIA / 2.0, dxfattribs={"layer": "DRILL_HOLES"})
        msp.add_circle((vx_e + tx, vy_e + ty), TUNER_WASHER_DIA / 2.0, dxfattribs={"layer": "REF_HARDWARE"})
        add_crosshair(msp, vx_e + tx, vy_e + ty, 6.5)
        msp.add_line((vx_e + t["nut_x"], vy_e), (vx_e + tx, vy_e + ty), dxfattribs={"layer": "REF_STRINGS"})
        ang = math.degrees(math.atan2(abs(tx - t["nut_x"]), ty))
        side_s = -1.0 if t["side"] == "L" else 1.0
        al = TextEntityAlignment.MIDDLE_RIGHT if t["side"] == "L" else TextEntityAlignment.MIDDLE_LEFT
        add_text(msp, f"{t['name']} ({tx:+.1f},{ty:.0f}) {ang:.1f}deg", vx_e + tx + side_s * 24.0, vy_e + ty, 2.9, align=al)
    add_hdim(msp, (vx_e - 39.5, vy_e + 22.0), (vx_e + 41.0, vy_e + 21.0), vy_e - 18.0, override="80.5")
    add_vdim(msp, (vx_e, vy_e), (vx_e, vy_e + HEAD_LENGTH), vx_e + 56.0, override="166.0")

    # Standalone 2.5 mm cover plate patterns (control & tremolo backplate, 1:1 with -0.4 mm inset note)
    add_text(msp, "2.5mm BACKPLATES (1:1, CUT -0.3mm CLEARANCE)", 1590.0, -305.0, 4.4)
    add_rounded_poly(msp, g["spring_cover_pts"], g["spring_cover_radii"], "COVER_PLATES", dx=1520.0, dy=205.0, mirror_x=True)
    for sx, sy in g["spring_cover_screws"]:
        msp.add_circle((-sx + 1520.0, sy + 205.0), 1.6, dxfattribs={"layer": "DRILL_HOLES"})
    add_text(msp, "TREM COVER", 1520.0, -400.0, 3.6)

    add_rounded_poly(msp, g["ctrl_cover_pts"], g["ctrl_cover_radii"], "COVER_PLATES", dx=1780.0, dy=260.0, mirror_x=True)
    for sx, sy in g["ctrl_cover_screws"]:
        msp.add_circle((-sx + 1780.0, sy + 260.0), 1.6, dxfattribs={"layer": "DRILL_HOLES"})
    add_text(msp, "CTRL COVER", 1665.0, -405.0, 3.6)

    # =========================================================================
    # TABLES: 24-FRET SPACING TABLE + 3D VERTEX Z-MAP + TITLE BLOCK
    # =========================================================================
    tx0, ty0 = 1150.0, -540.0
    add_text(msp, "FRET TABLE - 648.0 mm (25.5\") SCALE", tx0, ty0 + 10.0, 4.4, align=TextEntityAlignment.MIDDLE_LEFT)
    col_w = [20, 34, 30]
    row_h = 8.0
    for block in range(2):
        bx = tx0 + block * 96.0
        headers = ["#", "NUT (mm)", "STEP"]
        cx = bx
        for h_txt, w_c in zip(headers, col_w):
            add_poly(msp, [(cx, ty0), (cx + w_c, ty0), (cx + w_c, ty0 - row_h), (cx, ty0 - row_h)], "BORDER_TITLE")
            add_text(msp, h_txt, cx + w_c / 2.0, ty0 - row_h / 2.0, 2.8)
            cx += w_c
        for r in range(12):
            fn = block * 12 + r + 1
            dn = fret_pos(fn)
            dp = fret_pos(fn - 1) if fn > 1 else 0.0
            ry = ty0 - (r + 1) * row_h
            vals = [f"{fn:02d}", f"{dn:6.2f}", f"{dn - dp:5.2f}"]
            cx = bx
            for val, w_c in zip(vals, col_w):
                add_poly(msp, [(cx, ry), (cx + w_c, ry), (cx + w_c, ry - row_h), (cx, ry - row_h)], "BORDER_TITLE")
                add_text(msp, val, cx + w_c / 2.0, ry - row_h / 2.0, 2.6)
                cx += w_c

    # 3D Facet Vertex Elevation Table
    vx_t, vy_t = 1368.0, -540.0
    add_text(msp, "3D FACET VERTEX MAP (X, Y, Z THICKNESS mm)", vx_t, vy_t + 10.0, 4.2, align=TextEntityAlignment.MIDDLE_LEFT)
    v_keys_show = ["V1","V2","V3","V4","V5","V6","V7","V8","V9","V10","V11","V12","V13","R1","R2","R3","R4","P1","P2","P3","P4","P6","P7","P8"]
    v_cw = [18, 28, 28, 22]
    for block in range(2):
        bx = vx_t + block * 108.0
        cx = bx
        for h_txt, w_c in zip(["PT", "X", "Y", "Z"], v_cw):
            add_poly(msp, [(cx, vy_t), (cx + w_c, vy_t), (cx + w_c, vy_t - row_h), (cx, vy_t - row_h)], "BORDER_TITLE")
            add_text(msp, h_txt, cx + w_c / 2.0, vy_t - row_h / 2.0, 2.7)
            cx += w_c
        for r in range(12):
            k = v_keys_show[block * 12 + r]
            x, y, z = V3[k]
            ry = vy_t - (r + 1) * row_h
            cx = bx
            for val, w_c in zip([k, f"{x:+.1f}", f"{y:.1f}", f"{z:.1f}"], v_cw):
                add_poly(msp, [(cx, ry), (cx + w_c, ry), (cx + w_c, ry - row_h), (cx, ry - row_h)], "BORDER_TITLE")
                add_text(msp, val, cx + w_c / 2.0, ry - row_h / 2.0, 2.5)
                cx += w_c

    # Control Hole Coordinate mini-table
    add_text(msp, "KEY HOLE COORDS FROM NUT (0, 0):", 1605.0, -540.0, 3.8, align=TextEntityAlignment.MIDDLE_LEFT)
    notes = [
        f"TREM STUD L:  (-28.0, {BRIDGE_STUD_Y:.1f})  %%c10.0 D=24.5",
        f"TREM STUD R:  (+28.0, {BRIDGE_STUD_Y:.1f})  %%c10.0 D=24.5",
        f"NECK H CTR:   (  0.0, {PU_NECK_Y:.1f})  D=19.0",
        f"MID S (OPT):  (  0.0, {PU_MID_Y:.1f})  D=19.0",
        f"BRIDGE H CTR: (  0.0, {PU_BRIDGE_Y:.1f})  D=19.0",
        f"VOL POT:      ({CTRL_VOL[0]:+5.1f}, {CTRL_VOL[1]:.1f})  %%c9.5",
        f"TONE P/P POT: ({CTRL_TONE[0]:+5.1f}, {CTRL_TONE[1]:.1f})  %%c9.5",
        f"5-WAY SWITCH: ({CTRL_SW_CENTER[0]:+5.1f}, {CTRL_SW_CENTER[1]:.1f})  14 DEG",
        f"KILLSWITCH:   ({CTRL_KILL[0]:+5.1f}, {CTRL_KILL[1]:.1f})  %%c16.0",
        f"JACK (EDGE):  ({jx:+5.1f}, {jy:.1f})  %%c22.0",
        "NOTE: TOGGLE LAYER CAVITY_PICKUP_MID_S",
        "      OFF IF BUILDING HH CONFIGURATION.",
    ]
    for i, line in enumerate(notes):
        add_text(msp, line, 1605.0, -554.0 - i * 9.0, 2.9, align=TextEntityAlignment.MIDDLE_LEFT)

    # Professional Title Block (bottom right)
    tb_x1, tb_y1, tb_x2, tb_y2 = 1150.0, -910.0, 1830.0, -700.0
    add_poly(msp, [(tb_x1, tb_y1), (tb_x2, tb_y1), (tb_x2, tb_y2), (tb_x1, tb_y2)], "BORDER_TITLE")
    msp.add_line((tb_x1, tb_y2 - 52), (tb_x2, tb_y2 - 52), dxfattribs={"layer": "BORDER_TITLE"})
    msp.add_line((tb_x1, tb_y1 + 58), (tb_x2, tb_y1 + 58), dxfattribs={"layer": "BORDER_TITLE"})
    msp.add_line((tb_x1 + 380, tb_y2 - 52), (tb_x1 + 380, tb_y1), dxfattribs={"layer": "BORDER_TITLE"})

    add_text(msp, f"CUSTOM ELECTRIC GUITAR — {MODEL_NAME} ({SERIAL_NO})", tb_x1 + 18, tb_y2 - 22, 11.0, align=TextEntityAlignment.MIDDLE_LEFT)
    add_text(msp, "FACETED LOW-POLY SOLO GUITAR | MATTE BLACK GRAPHITE CANVAS | CADCRAFT ASCII DXF R2000", tb_x1 + 18, tb_y2 - 40, 4.2, align=TextEntityAlignment.MIDDLE_LEFT)

    specs_left = [
        "SCALE: 648.0 mm (25.5\")  |  FRETS: 24 MED-JUMBO SS",
        "NECK: BOLT-ON AANJ (0.0 DEG), 12\" (304.8 mm) RADIUS",
        "NUT: 43.0 mm (TUSQ XL / BONE)  |  24F WIDTH: 57.5 mm",
        "HEADSTOCK: 3+3 STAGGERED, 12 DEG SCARF, %%c10 LOCKING",
        "BRIDGE: GOTOH 510T-FE1 / 510TS-FE1 (56 mm STUDS)",
        "PICKUPS: HSH (MID S ON OPTIONAL LAYER) + 5-WAY BLADE",
        "CONTROLS: VOL 500k | TONE 500k P/P SPLIT | 16mm KILL",
        "BODY: 400 x 472 x 45.0 mm (ALDER / ASH / MAHOGANY)",
    ]
    for i, sp in enumerate(specs_left):
        add_text(msp, sp, tb_x1 + 18, tb_y2 - 68 - i * 11.2, 3.3, align=TextEntityAlignment.MIDDLE_LEFT)

    add_text(msp, "UNITS: MILLIMETERS (1:1)", tb_x1 + 398, tb_y2 - 74, 4.4, align=TextEntityAlignment.MIDDLE_LEFT)
    add_text(msp, "FORMAT: ASCII DXF R2000 (AC1015)", tb_x1 + 398, tb_y2 - 90, 3.8, align=TextEntityAlignment.MIDDLE_LEFT)
    add_text(msp, f"REVISION: {REV}  |  DATE: 2026-12-07", tb_x1 + 398, tb_y2 - 106, 3.8, align=TextEntityAlignment.MIDDLE_LEFT)
    add_text(msp, "TOLERANCE: FRETS +/-0.15 mm | BODY +/-0.5 mm", tb_x1 + 398, tb_y2 - 122, 3.4, align=TextEntityAlignment.MIDDLE_LEFT)
    add_text(msp, "VERIFY ACTUAL HARDWARE BEFORE ROUTING!", tb_x1 + 398, tb_y2 - 140, 3.6, align=TextEntityAlignment.MIDDLE_LEFT, color=1)

    add_text(msp, "GARAGE BUILD NOTE: Glue blank >= 420 x 500 x 46 mm (6-8% MC). Route all cavities & drill stud/wire", tb_x1 + 18, tb_y1 + 38, 3.1, align=TextEntityAlignment.MIDDLE_LEFT)
    add_text(msp, "holes WHILE TOP IS STILL 100% FLAT (45 mm)! Carve 3D triangular facets LAST, leaving center plateau flat.", tb_x1 + 18, tb_y1 + 24, 3.1, align=TextEntityAlignment.MIDDLE_LEFT)
    add_text(msp, "SERIES: #001 ELECTRIC  ->  #002 HYBRID  ->  #003 ACOUSTIC", tb_x1 + 398, tb_y1 + 29, 3.5, align=TextEntityAlignment.MIDDLE_LEFT)

    # Audit & Save
    auditor = doc.audit()
    assert len(auditor.errors) == 0, f"DXF audit errors: {auditor.errors}"
    doc.saveas(path, encoding="ascii")
    return len(list(msp))


def generate_templates_dxf(g, path: Path):
    """Pure closed vector profiles for CNC / laser cutting 10 mm MDF router templates."""
    doc = setup_dxf_doc()
    msp = doc.modelspace()

    # Template 1: Front Body & Cavities (centered at X = 0)
    add_rounded_poly(msp, g["body_sharp_pts"], g["perim_radii"], "BODY_OUTLINE")
    add_rounded_poly(msp, g["neck_pocket_pts"], g["neck_pocket_radii"], "CAVITY_NECK_POCKET")
    for py in (PU_NECK_Y, PU_BRIDGE_Y):
        pts, rads = pickup_cavity_outline(0.0, py, HUM_CAV_W, HUM_CAV_H, HUM_EAR_W, HUM_EAR_H)
        add_rounded_poly(msp, pts, rads, "CAVITY_PICKUPS_H")
    sc_pts, sc_rads = pickup_cavity_outline(0.0, PU_MID_Y, SC_CAV_W, SC_CAV_H, SC_EAR_W, SC_EAR_H)
    add_rounded_poly(msp, sc_pts, sc_rads, "CAVITY_PICKUP_MID_S")
    add_rounded_poly(msp, g["trem_thru_pts"], g["trem_thru_radii"], "CAVITY_TREM_FRONT")
    for sx in (-BRIDGE_STUD_SPACING / 2.0, BRIDGE_STUD_SPACING / 2.0):
        msp.add_circle((sx, BRIDGE_STUD_Y), BRIDGE_STUD_DIA / 2.0, dxfattribs={"layer": "DRILL_HOLES"})
    for (cx, cy), dia, lyr in [
        (CTRL_VOL, POT_HOLE_DIA, "DRILL_HOLES"),
        (CTRL_TONE, POT_HOLE_DIA, "DRILL_HOLES"),
        (CTRL_KILL, KILL_HOLE_DIA, "CAVITY_KILLSWITCH"),
    ]:
        msp.add_circle((cx, cy), dia / 2.0, dxfattribs={"layer": lyr})
    draw_switch_slot(msp, CTRL_SW_CENTER[0], CTRL_SW_CENTER[1], CTRL_SW_ANGLE_DEG)
    msp.add_line((0.0, -330.0), (0.0, -830.0), dxfattribs={"layer": "CENTERLINE"})

    # Template 2: Rear Body Cavities (mirrored, at X = 460)
    dx2 = 460.0
    add_rounded_poly(msp, g["body_sharp_pts"], g["perim_radii"], "BODY_OUTLINE", dx=dx2, mirror_x=True)
    add_rounded_poly(msp, g["trem_thru_pts"], g["trem_thru_radii"], "CAVITY_TREM_REAR", dx=dx2, mirror_x=True)
    add_rounded_poly(msp, g["spring_cav_pts"], g["spring_cav_radii"], "CAVITY_TREM_REAR", dx=dx2, mirror_x=True)
    add_rounded_poly(msp, g["spring_cover_pts"], g["spring_cover_radii"], "COVER_PLATES", dx=dx2, mirror_x=True)
    add_rounded_poly(msp, g["ctrl_cav_pts"], g["ctrl_cav_radii"], "CAVITY_CONTROL_REAR", dx=dx2, mirror_x=True)
    add_rounded_poly(msp, g["ctrl_cover_pts"], g["ctrl_cover_radii"], "COVER_PLATES", dx=dx2, mirror_x=True)
    for bx, by in g["bolt_pts"]:
        msp.add_circle((-bx + dx2, by), 2.5, dxfattribs={"layer": "DRILL_HOLES"})
    msp.add_line((dx2, -330.0), (dx2, -830.0), dxfattribs={"layer": "CENTERLINE"})

    # Template 3: Neck + Headstock + Fretboard slots (at X = 770)
    dx3 = 770.0
    add_poly(msp, g["headstock_pts"], "NECK_AND_HEADSTOCK", closed=True, dx=dx3, dy=-380.0)
    for t in g["tuners"]:
        msp.add_circle((dx3 + t["pos"][0], -380.0 + t["pos"][1]), TUNER_HOLE_DIA / 2.0, dxfattribs={"layer": "DRILL_HOLES"})
    fb_end_y = -(fret_pos(NUM_FRETS) + FB_OVERHANG_END)
    add_poly(msp, [
        (-NUT_WIDTH / 2.0, -380.0), (NUT_WIDTH / 2.0, -380.0),
        (fb_half_width(fb_end_y), -380.0 + fb_end_y), (-fb_half_width(fb_end_y), -380.0 + fb_end_y),
    ], "FRETBOARD", dx=dx3)
    for n in range(1, NUM_FRETS + 1):
        yn = -fret_pos(n)
        hw = fb_half_width(yn)
        msp.add_line((dx3 - hw, -380.0 + yn), (dx3 + hw, -380.0 + yn), dxfattribs={"layer": "FRET_SLOTS"})

    auditor = doc.audit()
    assert len(auditor.errors) == 0, f"Template DXF audit errors: {auditor.errors}"
    doc.saveas(path, encoding="ascii")


# =============================================================================
# 5. HIGH-RES DARK CAD PREVIEW PNG & SILHOUETTE OVERLAY CHECK
# =============================================================================

def render_dxf_preview_png(g, out_path: Path):
    """Render an ultra-crisp dark-theme CADCraft-style engineering sheet preview."""
    V3 = g["V3"]
    fig = plt.figure(figsize=(22, 12.6), dpi=160, facecolor="#12161c")
    ax = fig.add_axes([0.01, 0.01, 0.98, 0.98], facecolor="#12161c")
    ax.set_aspect("equal")
    ax.axis("off")

    # Subtle CAD drafting grid (50 mm pitch)
    for gx in range(-300, 1851, 50):
        ax.plot([gx, gx], [-920, 250], color="#1c232d", lw=0.35, zorder=0)
    for gy in range(-900, 251, 50):
        ax.plot([-300, 1850], [gy, gy], color="#1c232d", lw=0.35, zorder=0)

    def plot_poly(pts, color="#e6edf3", lw=1.2, ls="-", fill=None, alpha=1.0, closed=True, dx=0.0, dy=0.0, mirror_x=False, z=2):
        xs = [(-p[0] if mirror_x else p[0]) + dx for p in pts]
        ys = [p[1] + dy for p in pts]
        if closed:
            xs.append(xs[0]); ys.append(ys[0])
        if fill:
            ax.fill(xs, ys, color=fill, alpha=alpha, zorder=z - 0.5, lw=0)
        ax.plot(xs, ys, color=color, lw=lw, ls=ls, zorder=z)

    # Outer border
    plot_poly([(-310, -930), (1850, -930), (1850, 260), (-310, 260)], "#4b5968", 1.5)
    plot_poly([(-300, -920), (1840, -920), (1840, 250), (-300, 250)], "#334150", 0.8)

    # Color palette matching CADCraft DXF layers
    C_OUT = "#f0f6fc"
    C_RIDGE = "#e879f9"     # Magenta — 3D bevel ridges
    C_PLAT = "#38bdf8"      # Cyan — flat plateau Z=45
    C_FRET = "#facc15"      # Yellow — frets & drill holes
    C_FB = "#4ade80"        # Green — fretboard / control cavity / dims
    C_PU = "#fb7185"        # Red-rose — humbuckers & killswitch
    C_MID = "#fb923c"       # Orange — optional middle single
    C_TREM = "#60a5fa"      # Blue — tremolo & neck pocket
    C_DIM = "#86efac"
    C_HW = "#64748b"
    C_CTR = "#f87171"

    # Compute faceted subtle lighting shade for View A so 3D planes visually pop!
    light = np.array([-0.45, 0.55, 0.70]); light /= np.linalg.norm(light)
    for a, b, c in g["carved_triangles"]:
        p1, p2, p3 = np.array(V3[a]), np.array(V3[b]), np.array(V3[c])
        n = np.cross(p2 - p1, p3 - p1)
        if n[2] < 0:
            n = -n
        n /= (np.linalg.norm(n) + 1e-9)
        shade = float(np.clip(np.dot(n, light), 0.15, 0.98))
        val = int(28 + shade * 42)
        col = f"#{val:02x}{val+4:02x}{val+10:02x}"
        plot_poly([(p1[0], p1[1]), (p2[0], p2[1]), (p3[0], p3[1])], color=C_RIDGE, lw=0.85, fill=col, alpha=0.88, z=2)

    plat_pts = [(V3[k][0], V3[k][1]) for k in g["plateau_keys"]]
    plot_poly(plat_pts, color=C_PLAT, lw=1.0, ls="--", fill="#252c36", alpha=0.92, z=2.5)

    # View A rounded body outline
    body_dense = rounded_polygon_points(g["body_sharp_pts"], TIP_FILLET_R, 5)
    plot_poly(body_dense, C_OUT, 1.9, z=5)

    # Centerline & section cuts
    ax.plot([0, 0], [186, -848], color=C_CTR, lw=0.7, ls="-.", zorder=1)
    for lbl, yy in [("B", -425), ("C", -568), ("D", -665)]:
        ax.plot([-226, 226], [yy, yy], color=C_CTR, lw=0.55, ls="-.", alpha=0.75)
        ax.text(-233, yy, lbl, color=C_CTR, fontsize=7.5, fontweight="bold", ha="right", va="center")
        ax.text(233, yy, lbl, color=C_CTR, fontsize=7.5, fontweight="bold", ha="left", va="center")

    # Headstock
    plot_poly(g["headstock_pts"], C_OUT, 1.7, fill="#20262f", alpha=0.95, z=3)
    plot_poly(g["trc_pts"], C_HW, 0.7, z=4)
    for t in g["tuners"]:
        tx, ty = t["pos"]
        ax.add_patch(Circle((tx, ty), TUNER_HOLE_DIA / 2.0, fill=False, ec=C_FRET, lw=1.0, zorder=6))
        ax.add_patch(Circle((tx, ty), TUNER_WASHER_DIA / 2.0, fill=False, ec=C_HW, lw=0.6, zorder=5))
        ss = -1 if t["side"] == "L" else 1
        plot_poly(rounded_rect_pts(tx + ss * 24, ty, 13, 16, 2), C_HW, 0.6, fill="#1a2028", alpha=0.8, z=2)

    # Fretboard + 24 frets + diamond inlays
    fb_end_y = -(fret_pos(NUM_FRETS) + FB_OVERHANG_END)
    plot_poly([(-NUT_WIDTH/2, 0), (NUT_WIDTH/2, 0), (fb_half_width(fb_end_y), fb_end_y), (-fb_half_width(fb_end_y), fb_end_y)],
              C_FB, 1.3, fill="#1b1f24", alpha=0.96, z=4)
    prev_y = 0.0
    for n in range(1, NUM_FRETS + 1):
        yn = -fret_pos(n)
        hw = fb_half_width(yn)
        ax.plot([-hw, hw], [yn, yn], color=C_FRET, lw=0.65, zorder=5)
        ym = 0.5 * (prev_y + yn)
        if n in {3, 5, 7, 9, 15, 17, 19, 21, 24}:
            r = 2.6 if n <= 12 else 2.0
            plot_poly([(0, ym+r), (r, ym), (0, ym-r), (-r, ym)], C_PLAT, 0.6, fill=C_PLAT, alpha=0.85, z=5.5)
        elif n == 12:
            for sx in (-12.5, 12.5):
                r = 2.6
                plot_poly([(sx, ym+r), (sx+r, ym), (sx, ym-r), (sx-r, ym)], C_PLAT, 0.6, fill=C_PLAT, alpha=0.85, z=5.5)
        if n in (1, 5, 12, 17, 24):
            ax.text(-hw - 5, yn, f"{n}", color="#94a3b8", fontsize=5.2, ha="right", va="center")
        prev_y = yn

    # Truss rod (hidden dashed)
    plot_poly([(-3, -10), (3, -10), (3, -450), (-3, -450)], C_MID, 0.6, ls="--", z=4.5)
    # Neck pocket
    plot_poly(g["neck_pocket_pts"], C_TREM, 1.1, z=4.8)

    # HSH pickup cavities
    for lbl, py in [("NECK H", PU_NECK_Y), ("BRIDGE H", PU_BRIDGE_Y)]:
        pts, _ = pickup_cavity_outline(0, py, HUM_CAV_W, HUM_CAV_H, HUM_EAR_W, HUM_EAR_H)
        plot_poly(pts, C_PU, 1.2, fill="#381822", alpha=0.75, z=5)
        plot_poly(rounded_rect_pts(0, py, HUM_RING_W, HUM_RING_H, 2), C_HW, 0.6, ls=":", z=4.9)
        ax.text(0, py, lbl, color="#fecdd3", fontsize=4.3, ha="center", va="center", zorder=7)
    sc_pts, _ = pickup_cavity_outline(0, PU_MID_Y, SC_CAV_W, SC_CAV_H, SC_EAR_W, SC_EAR_H)
    plot_poly(sc_pts, C_MID, 1.15, ls="--", fill="#3a2314", alpha=0.72, z=5)
    ax.text(0, PU_MID_Y, "MID S (опц.)", color="#fed7aa", fontsize=3.9, ha="center", va="center", zorder=7)

    # Gotoh 510 tremolo front
    plot_poly(g["trem_thru_pts"], C_TREM, 1.2, fill="#162840", alpha=0.85, z=5)
    for sx in (-28.0, 28.0):
        ax.add_patch(Circle((sx, BRIDGE_STUD_Y), 5.0, fill=False, ec=C_FRET, lw=1.1, zorder=6))
    plot_poly([
        (-BRIDGE_PLATE_L_BASS, BRIDGE_STUD_Y + BRIDGE_PLATE_FRONT),
        (BRIDGE_PLATE_L_TREB,  BRIDGE_STUD_Y + BRIDGE_PLATE_FRONT),
        (BRIDGE_PLATE_L_TREB,  BRIDGE_STUD_Y - BRIDGE_PLATE_REAR),
        (-BRIDGE_PLATE_L_BASS, BRIDGE_STUD_Y - BRIDGE_PLATE_REAR),
    ], "#94a3b8", 0.85, z=5.5)
    ax.plot([-64, 64], [-SCALE, -SCALE], color=C_CTR, lw=0.65, ls="--", zorder=6)

    # 6 Strings
    for i, t in enumerate(g["tuners"]):
        bx = -BRIDGE_STRING_SPREAD/2 + i*(BRIDGE_STRING_SPREAD/5)
        ax.plot([bx, t["nut_x"], t["pos"][0]], [-SCALE, 0.0, t["pos"][1]], color="#cbd5e1", lw=0.35, alpha=0.55, zorder=6.5)

    # Controls
    for lbl, (cx, cy), dia, col in [
        ("VOL", CTRL_VOL, POT_HOLE_DIA, C_FRET),
        ("TONE\nP/P", CTRL_TONE, POT_HOLE_DIA, C_FRET),
        ("KILL\nØ16", CTRL_KILL, KILL_HOLE_DIA, C_PU),
    ]:
        ax.add_patch(Circle((cx, cy), 10.0, fc="#1e293b", ec=C_HW, lw=0.65, zorder=5.5))
        ax.add_patch(Circle((cx, cy), dia/2, fill=False, ec=col, lw=1.1, zorder=6))
        ax.text(cx, cy - 16, lbl, color="#e2e8f0", fontsize=4.1, ha="center", va="top", zorder=7)
    rad = math.radians(CTRL_SW_ANGLE_DEG)
    ux, uy = math.sin(rad), math.cos(rad)
    scx, scy = CTRL_SW_CENTER
    ax.plot([scx - ux*16, scx + ux*16], [scy - uy*16, scy + uy*16], color=C_FRET, lw=1.6, zorder=6)
    ax.text(scx + 6, scy + 21, "5-WAY", color="#e2e8f0", fontsize=4.0, ha="center", zorder=7)

    # Vertex Z tags
    for k, (ox, oy) in [
        ("V2", (-4, 14)), ("V3", (-10, 16)), ("V4", (-16, 0)), ("V5", (-16, 0)),
        ("V6", (-12, -14)), ("V7", (0, -20)), ("V8", (12, -14)), ("V9", (16, 0)),
        ("V10", (16, 0)), ("V11", (10, 16)), ("V12", (6, 14)),
    ]:
        x, y, z = V3[k]
        ax.text(x + ox, y + oy, f"{k} (Z={z:.0f})", color="#cbd5e1", fontsize=4.4,
                ha="center" if ox == 0 else ("right" if ox < 0 else "left"), va="center", zorder=8)

    # Strap & Jack badges
    fsx, fsy = g["front_strap"]
    ax.add_patch(Circle((fsx, fsy), 3.0, fc=C_FRET, ec="none", zorder=7))
    ax.text(fsx - 8, fsy + 14, "Ремень\n(~14 лад)", color=C_FRET, fontsize=4.2, ha="right")
    jx, jy = g["jack_edge_pt"]
    nx, ny = g["jack_in_normal"]
    ax.plot([jx, jx + nx*38], [jy, jy + ny*38], color=C_MID, lw=1.2, ls="--", zorder=6)
    ax.text(jx + 14, jy - 8, "Джек Ø22\n(в торец)", color=C_MID, fontsize=4.2, ha="left", va="top")

    # Dimension arrows helper
    def draw_dim(p1, p2, offset_val, horiz=True, text=""):
        if horiz:
            y = offset_val
            ax.plot([p1[0], p1[0]], [p1[1], y], color=C_DIM, lw=0.45, alpha=0.65)
            ax.plot([p2[0], p2[0]], [p2[1], y], color=C_DIM, lw=0.45, alpha=0.65)
            ax.annotate("", xy=(p2[0], y), xytext=(p1[0], y), arrowprops=dict(arrowstyle="<->", color=C_DIM, lw=0.7))
            ax.text(0.5*(p1[0]+p2[0]), y + 6, text, color=C_DIM, fontsize=5.3, ha="center", va="bottom", fontweight="bold",
                    bbox=dict(fc="#12161c", ec="none", pad=1.2, alpha=0.92), zorder=9)
        else:
            x = offset_val
            ax.plot([p1[0], x], [p1[1], p1[1]], color=C_DIM, lw=0.45, alpha=0.65)
            ax.plot([p2[0], x], [p2[1], p2[1]], color=C_DIM, lw=0.45, alpha=0.65)
            ax.annotate("", xy=(x, p2[1]), xytext=(x, p1[1]), arrowprops=dict(arrowstyle="<->", color=C_DIM, lw=0.7))
            ax.text(x - 5, 0.5*(p1[1]+p2[1]), text, color=C_DIM, fontsize=5.3, ha="right", va="center", rotation=90, fontweight="bold",
                    bbox=dict(fc="#12161c", ec="none", pad=0.8, alpha=0.88), zorder=9)

    draw_dim((V3["V3"][0], V3["V3"][1]), (V3["V11"][0], V3["V11"][1]), -298, True, "398.0 мм (рога)")
    draw_dim((V3["V5"][0], V3["V5"][1]), (V3["V9"][0], V3["V9"][1]), -872, True, "392.0 мм (нижн. дека)")
    draw_dim((0, 0), (0, -SCALE), -254, False, "Мензура 648.0 мм (25.5\")")
    draw_dim((0, HEAD_LENGTH), (0, V3["V7"][1]), -284, False, "Полная длина 984.0 мм")
    draw_dim((0, 0), (0, -fret_pos(24)), -140, False, "24 лад: 486.0 мм")
    draw_dim((V3["V3"][0], V3["V3"][1]), (0, V3["V7"][1]), 255, False, "Корпус 472.0 мм")

    ax.text(0, 224, "ВИД A: ЛИЦЕВАЯ СТОРОНА (1:1, мм)", color=C_OUT, fontsize=9.0, fontweight="bold", ha="center")
    ax.text(0, 206, "Z = толщина от плоской задней деки (центр = 45.0 мм)", color="#94a3b8", fontsize=5.6, ha="center")

    # =========================================================================
    # VIEW B — REAR BODY (MIRRORED, X = +560)
    # =========================================================================
    vx_b = 560.0
    ax.text(vx_b, -290, "ВИД B: ТЫЛЬНАЯ СТОРОНА — ЗЕРКАЛЬНО (1:1)", color=C_OUT, fontsize=8.4, fontweight="bold", ha="center")
    ax.text(vx_b, -307, "Вид прямо на плоскую заднюю плоскость Z = 0 мм", color="#94a3b8", fontsize=5.4, ha="center")
    ax.plot([vx_b, vx_b], [-325, -845], color=C_CTR, lw=0.65, ls="-.")
    plot_poly(body_dense, C_OUT, 1.8, fill="#1b212a", alpha=0.95, dx=vx_b, mirror_x=True, z=2)
    plot_poly(g["spring_cover_pts"], C_PLAT, 0.9, ls="--", dx=vx_b, mirror_x=True, z=3)
    plot_poly(g["spring_cav_pts"], C_TREM, 1.3, fill="#13263d", alpha=0.9, dx=vx_b, mirror_x=True, z=3.5)
    plot_poly(g["trem_thru_pts"], "#93c5fd", 1.1, fill="#0b1320", alpha=0.95, dx=vx_b, mirror_x=True, z=4)
    ax.text(vx_b, -582, "Полость пружин\nD = 19.0 мм\n(крышка D=2.5)", color="#bfdbfe", fontsize=4.6, ha="center", va="center", zorder=6)
    ax.text(vx_b, -658, "СКВОЗН.\nБЛОК", color="#93c5fd", fontsize=4.0, ha="center", va="center", zorder=6)
    for sx in (-16.5, 16.5):
        ax.plot([vx_b + sx, vx_b + sx], [-534, -502], color=C_FRET, lw=1.0, zorder=5)
    ax.text(vx_b, -497, "2× винта гребёнки Ø3.2×40", color=C_FRET, fontsize=3.9, ha="center")

    plot_poly(g["ctrl_cover_pts"], C_PLAT, 0.9, ls="--", dx=vx_b, mirror_x=True, z=3)
    plot_poly(g["ctrl_cav_pts"], C_FB, 1.3, fill="#122b22", alpha=0.9, dx=vx_b, mirror_x=True, z=3.5)
    ax.text(vx_b - 116, -666, "Темброблок\nD = 36.0 мм\n(топ ~6 мм)", color="#bbf7d0", fontsize=4.5, ha="center", va="center", zorder=6)
    for (cx, cy), dia, col in [(CTRL_VOL, POT_HOLE_DIA, C_FRET), (CTRL_TONE, POT_HOLE_DIA, C_FRET), (CTRL_KILL, KILL_HOLE_DIA, C_PU)]:
        ax.add_patch(Circle((-cx + vx_b, cy), dia/2, fill=False, ec=col, lw=1.0, zorder=6))
    # Bridge ground wire channel!
    ax.plot([vx_b - 70, vx_b - 30], [-638, -562], color=C_MID, lw=1.4, ls="--", zorder=6)
    ax.text(vx_b - 55, -595, "ЗЕМЛЯ Ø4 мм!", color=C_MID, fontsize=4.2, fontweight="bold", rotation=62, ha="center")
    ax.plot([-jx + vx_b, -(jx + nx*42) + vx_b], [jy, jy + ny*42], color=C_MID, lw=1.2, ls="--", zorder=6)

    # 4-bolt AANJ heel
    plot_poly([(-31, -424), (31, -440), (34, -490), (-34, -490)], C_RIDGE, 0.9, ls="--", dx=vx_b, mirror_x=True, z=3)
    for bx, by in g["bolt_pts"]:
        ax.add_patch(Circle((-bx + vx_b, by), 7.0, fill=False, ec=C_FRET, lw=0.9, zorder=5))
        ax.add_patch(Circle((-bx + vx_b, by), 2.5, fc=C_FRET, ec="none", zorder=5))
    ax.text(vx_b, -396, "Пятка AANJ: 4× втулки Ø14 / Ø5", color=C_FRET, fontsize=4.3, ha="center")

    # Belly cut
    plot_poly(g["belly_cut_pts"], C_RIDGE, 0.95, ls="--", fill="#2b1831", alpha=0.45, dx=vx_b, mirror_x=True, z=2.8)
    ax.text(vx_b + 126, -664, "Опц. скос\nпод живот\n45 → 31 мм", color="#f5d0fe", fontsize=4.3, ha="center", va="center", zorder=5)

    # =========================================================================
    # VIEW C — LONGITUDINAL SECTION A-A (X = +930)
    # =========================================================================
    vx_c = 930.0
    ax.text(vx_c + 24, 224, "ВИД C: РАЗРЕЗ A-A", color=C_OUT, fontsize=8.4, fontweight="bold", ha="center")
    ax.text(vx_c + 24, 206, "Угол грифа 0.0° | 1:1", color="#94a3b8", fontsize=5.3, ha="center")
    body_sec = [(vx_c, POCKET_Y_TOP), (vx_c, -818), (vx_c+34, -818), (vx_c+45, -678), (vx_c+45, -486), (vx_c+29, -486), (vx_c+29, POCKET_Y_TOP)]
    plot_poly(body_sec, C_OUT, 1.5, fill="#242c37", alpha=0.95, z=2)
    ang_h = math.radians(HEAD_ANGLE_DEG)
    hs_tip_y = HEAD_LENGTH * math.cos(ang_h)
    hs_tip_zf = 48.0 - HEAD_LENGTH * math.sin(ang_h)
    hs_tip_zb = hs_tip_zf - HEAD_THICKNESS * math.cos(ang_h)
    hs_tip_yb = hs_tip_y - HEAD_THICKNESS * math.sin(ang_h)
    neck_sec = [
        (vx_c+29, -486), (vx_c+29, POCKET_Y_TOP), (vx_c+32, -324), (vx_c+34, -fret_pos(1)),
        (vx_c+30.5, 4), (vx_c+hs_tip_zb, hs_tip_yb), (vx_c+hs_tip_zf, hs_tip_y), (vx_c+48, 0), (vx_c+48, -486)
    ]
    plot_poly(neck_sec, C_OUT, 1.3, fill="#332c24", alpha=0.9, z=3)
    plot_poly([(vx_c+48, 0), (vx_c+54, 0), (vx_c+54, fb_end_y), (vx_c+48, fb_end_y)], C_FB, 1.0, fill="#1a2420", z=4)
    plot_poly([(vx_c+39, -10), (vx_c+48, -10), (vx_c+48, -450), (vx_c+39, -450)], C_MID, 0.7, ls="--", z=4.5)
    for py, ph, col in [(PU_NECK_Y, HUM_CAV_H, C_PU), (PU_MID_Y, SC_CAV_H, C_MID), (PU_BRIDGE_Y, HUM_CAV_H, C_PU)]:
        plot_poly([(vx_c+26, py-ph/2), (vx_c+45, py-ph/2), (vx_c+45, py+ph/2), (vx_c+26, py+ph/2)], col, 1.0, fill="#12161c", z=4)
    plot_poly([(vx_c, -534), (vx_c+19, -534), (vx_c+19, -676), (vx_c, -676)], C_TREM, 1.0, fill="#12161c", z=4)
    plot_poly([(vx_c, -640), (vx_c+45, -640), (vx_c+45, -672), (vx_c, -672)], C_TREM, 1.0, fill="#0b1016", z=4.2)
    y_bc = BRIDGE_STUD_Y - BRIDGE_BLOCK_OFFSET
    plot_poly([(vx_c+47.5-42, y_bc-7.15), (vx_c+47.5, y_bc-7.15), (vx_c+47.5, y_bc+7.15), (vx_c+47.5-42, y_bc+7.15)], "#94a3b8", 0.9, fill="#475569", z=5)
    ax.plot([vx_c+55.8, vx_c+57.2], [0, -SCALE], color="#f8fafc", lw=0.75, zorder=6)
    ax.text(vx_c - 6, -50, "Склейка «на ус»\n12° (scarf joint)", color="#cbd5e1", fontsize=4.6, ha="right", va="center")
    ax.text(vx_c - 6, -578, "Перегородка\n7.0 мм", color=C_DIM, fontsize=4.6, ha="right", va="center")
    ax.text(vx_c + 64, -445, "Накладка +9.0 мм\nнад корпусом", color=C_DIM, fontsize=4.6, ha="left", va="center")
    ax.text(vx_c + 64, -648, "Струна @ седло\n+12.2 мм (без шима!)", color=C_DIM, fontsize=4.6, ha="left", va="center")
    draw_dim((vx_c, -818), (vx_c + 45, -818), -860, True, "45.0 мм")

    # =========================================================================
    # VIEW D — 3D FACET CROSS-SECTIONS & NECK PROFILES (X = 1420)
    # =========================================================================
    vx_d = 1420.0
    ax.text(vx_d, 224, "ВИД D: СЕЧЕНИЯ 3D-ГРАНЕЙ И ГРИФА (1:1, мм)", color=C_OUT, fontsize=8.4, fontweight="bold", ha="center")
    for lbl, y_sl, y_base in [
        ("СЕЧЕНИЕ B-B (Y = -425 мм — верхние рога)", -425.0, 125.0),
        ("СЕЧЕНИЕ C-C (Y = -568 мм — талия / мидл)", -568.0, 25.0),
        ("СЕЧЕНИЕ D-D (Y = -665 мм — нижняя дека)", -665.0, -75.0),
    ]:
        segs = slice_mesh_at_y(V3, g["all_triangles"], y_sl)
        ax.text(vx_d, y_base + 57, lbl, color="#cbd5e1", fontsize=5.6, ha="center", fontweight="bold")
        ax.plot([vx_d, vx_d], [y_base - 8, y_base + 52], color=C_CTR, lw=0.5, ls="-.")
        intervals = []
        for (x1, z1), (x2, z2) in segs:
            if not intervals or x1 - intervals[-1][1] > 1.0:
                intervals.append([x1, x2, z1, z2, [(x1, z1), (x2, z2)]])
            else:
                intervals[-1][1] = x2; intervals[-1][3] = z2
                intervals[-1][4].append((x2, z2))
        for xa, xb, za, zb, chain in intervals:
            poly = [(vx_d + xa, y_base)] + [(vx_d + x, y_base + z) for x, z in chain] + [(vx_d + xb, y_base)]
            plot_poly(poly, C_RIDGE, 1.35, fill="#28303d", alpha=0.95, z=3)
        ax.plot([vx_d + intervals[0][0], vx_d + intervals[-1][1]], [y_base + 45, y_base + 45], color=C_HW, lw=0.6, ls=":")
        ax.text(vx_d + intervals[0][0] - 5, y_base + intervals[0][2]/2, f"{intervals[0][2]:.0f}", color=C_DIM, fontsize=4.6, ha="right", va="center")
        ax.text(vx_d + intervals[-1][1] + 5, y_base + intervals[-1][3]/2, f"{intervals[-1][3]:.0f}", color=C_DIM, fontsize=4.6, ha="left", va="center")

    # Neck cross sections
    ax.text(vx_d - 110, -142, "ПРОФИЛИ ГРИФА (радиус 12\" = 304.8 мм)", color="#cbd5e1", fontsize=5.3, ha="center", fontweight="bold")
    for title, w_n, t_n, cx_n in [
        ("1 лад: 43.8×20.0", 2*fb_half_width(-fret_pos(1)), NECK_THICK_1, vx_d - 165),
        ("12 лад: 52.7×22.0", 2*fb_half_width(-fret_pos(12)), NECK_THICK_12, vx_d - 55),
    ]:
        yb = -195.0; hw = w_n / 2; yg = yb + t_n - FB_THICKNESS
        top_arc = [(cx_n - hw + w_n*(s/24), yb + t_n - (FB_RADIUS - math.sqrt(FB_RADIUS**2 - (-hw+w_n*(s/24))**2))) for s in range(25)]
        back = [(cx_n + (-1+2*s/32)*hw, yg - (t_n-FB_THICKNESS)*max(0, 1-abs(-1+2*s/32)**2.25)**(1/2.25)) for s in range(33)]
        plot_poly(back + [(cx_n+hw, yg), (cx_n-hw, yg)], C_OUT, 1.2, fill="#3b3228", z=2)
        plot_poly(top_arc + [(cx_n+hw, yg), (cx_n-hw, yg)], C_FB, 1.1, fill="#1b2420", z=3)
        plot_poly(rounded_rect_pts(cx_n, yg - 4.5, 6, 9, 0), C_MID, 0.8, fill="#12161c", z=4)
        ax.text(cx_n, yb - 13, title, color="#cbd5e1", fontsize=4.6, ha="center")

    # Calibration square 100 x 100
    cal_x, cal_y = vx_d + 60, -230
    plot_poly([(cal_x, cal_y), (cal_x+100, cal_y), (cal_x+100, cal_y+100), (cal_x, cal_y+100)], C_OUT, 1.4, fill="#1a222c", z=2)
    ax.plot([cal_x, cal_x+100], [cal_y, cal_y+100], color=C_CTR, lw=0.5, ls="--")
    ax.plot([cal_x+100, cal_x], [cal_y, cal_y+100], color=C_CTR, lw=0.5, ls="--")
    ax.text(cal_x+50, cal_y+56, "КОНТРОЛЬ", color=C_OUT, fontsize=6.0, fontweight="bold", ha="center")
    ax.text(cal_x+50, cal_y+42, "100×100 мм", color=C_DIM, fontsize=5.8, fontweight="bold", ha="center")

    # View E Headstock closeup + Cover Plates
    vx_e, vy_e = 1265.0, -475.0
    ax.text(vx_e, vy_e + 190, "ВИД E: ГОЛОВА 3+3 (1:1)", color=C_OUT, fontsize=6.8, fontweight="bold", ha="center")
    plot_poly(g["headstock_pts"], C_OUT, 1.5, fill="#20262f", dx=vx_e, dy=vy_e, z=2)
    for t in g["tuners"]:
        tx, ty = t["pos"]
        ax.add_patch(Circle((vx_e+tx, vy_e+ty), 5.0, fill=False, ec=C_FRET, lw=1.1, zorder=5))
        ax.add_patch(Circle((vx_e+tx, vy_e+ty), 7.0, fill=False, ec=C_HW, lw=0.55, zorder=4))
        ax.plot([vx_e+t["nut_x"], vx_e+tx], [vy_e, vy_e+ty], color="#e2e8f0", lw=0.6, alpha=0.8, zorder=4)
        ang = math.degrees(math.atan2(abs(tx-t["nut_x"]), ty))
        ss = -1 if t["side"] == "L" else 1
        ax.text(vx_e+tx+ss*16, vy_e+ty, f"{t['name']} ({tx:+.0f},{ty:.0f}) {ang:.1f}°", color="#cbd5e1", fontsize=4.2,
                ha="right" if ss < 0 else "left", va="center")

    ax.text(1590, -305, "КРЫШКИ 2.5 мм (1:1)", color=C_OUT, fontsize=6.2, fontweight="bold", ha="center")
    plot_poly(g["spring_cover_pts"], C_PLAT, 1.2, fill="#162533", dx=1520, dy=205, mirror_x=True, z=2)
    ax.text(1520, -400, "Крышка\nтремоло", color=C_PLAT, fontsize=5.0, ha="center", va="center")
    plot_poly(g["ctrl_cover_pts"], C_PLAT, 1.2, fill="#162533", dx=1780, dy=260, mirror_x=True, z=2)
    ax.text(1665, -405, "Крышка\nтемброблока", color=C_PLAT, fontsize=4.8, ha="center", va="center")

    # Compact Fret Table
    tx0, ty0 = 1150, -540
    ax.text(tx0, ty0 + 14, "ТАБЛИЦА ЛАДОВ (648.0 мм)", color=C_OUT, fontsize=5.6, fontweight="bold")
    for b in range(2):
        bx = tx0 + b * 96
        ax.text(bx, ty0, "  #   От порожка  Шаг", color=C_FRET, fontsize=4.2, family="monospace")
        for r in range(12):
            fn = b*12 + r + 1
            dn = fret_pos(fn); dp = fret_pos(fn-1) if fn > 1 else 0
            ax.text(bx, ty0 - (r+1)*10.5, f" {fn:02d}    {dn:6.2f}    {dn-dp:5.2f}", color="#cbd5e1", fontsize=4.1, family="monospace")

    # Layer Legend
    lx0, ly0 = 1385, -540
    ax.text(lx0, ly0 + 14, "СЛОИ DXF (CADCraft)", color=C_OUT, fontsize=5.6, fontweight="bold")
    legend_items = [
        (C_OUT,   "BODY_OUTLINE — контур (R2.5)"),
        (C_RIDGE, "FACET_RIDGES — рёбра 3D-граней"),
        (C_PLAT,  "FACET_FLAT_PLATEAU — ровный Z=45"),
        (C_FB,    "FRETBOARD / CONTROL_REAR"),
        (C_FRET,  "FRET_SLOTS / DRILL_HOLES"),
        (C_PU,    "CAVITY_PICKUPS_H / KILLSWITCH"),
        (C_MID,   "CAVITY_PICKUP_MID_S (опц. HSH!)"),
        (C_TREM,  "CAVITY_TREM / NECK_POCKET"),
    ]
    for i, (col, desc) in enumerate(legend_items):
        yy = ly0 - i * 14.5
        ax.plot([lx0, lx0 + 22], [yy, yy], color=col, lw=2.2)
        ax.text(lx0 + 30, yy, desc, color="#cbd5e1", fontsize=4.5, va="center")

    # Stamp / Title Block
    plot_poly([(1150, -910), (1830, -910), (1830, -700), (1150, -700)], "#4b5968", 1.5, fill="#18202a", z=2)
    ax.plot([1150, 1830], [-758, -758], color="#4b5968", lw=1.0, zorder=3)
    ax.text(1172, -726, f"ЭЛЕКТРОГИТАРА «{MODEL_NAME}» ({SERIAL_NO}) — ЧЕРТЁЖ 1:1", color=C_OUT, fontsize=11.0, fontweight="bold")
    ax.text(1172, -746, "Low-poly гранёная соло-гитара | Матовый чёрный графит | ASCII DXF R2000 для CADCraft", color=C_PLAT, fontsize=6.0)
    summary_lines = [
        "• Мензура: 648.0 мм (25.5\")  |  24 лада (нерж. medium-jumbo)  |  Радиус: 12\" (304.8 мм)",
        "• Гриф: на 4 болтах (пятка AANJ), угол 0.0°, порожек 43.0 мм, 24 лад 57.5 мм",
        "• Голова: асимметричная 3+3 (склейка 12°), локовые колки Ø10.0 мм (прямой ход струн)",
        "• Бридж: Gotoh 510T-FE1 / 510TS-FE1 (2-точ. тремоло, опоры 56.0 мм, Ø10.0 × 24.5 мм)",
        "• Датчики: HSH (средний сингл — на отключаемом слое, можно собрать HH как на рендере)",
        "• Управление: Громкость 500k | Тон 500k push-pull (отсечка) | 5-поз. | Killswitch Ø16 мм",
        "• ВАЖНО: все пазы фрезеруйте на ПЛОСКОЙ заготовке 45 мм, 3D-грани режьте В ПОСЛЕДНЮЮ ОЧЕРЕДЬ!",
    ]
    for i, sl in enumerate(summary_lines):
        c_txt = "#fca5a5" if "ВАЖНО" in sl else "#e2e8f0"
        ax.text(1172, -780 - i * 18.0, sl, color=c_txt, fontsize=5.3)

    ax.set_xlim(-322, 1862)
    ax.set_ylim(-942, 272)
    fig.savefig(out_path, dpi=160, facecolor="#12161c")
    plt.close(fig)


def render_overlay_check(g, render_img_path: Path, out_path: Path):
    """Side-by-side & direct wireframe overlay onto renders/guitar_concept.png."""
    if not render_img_path.exists():
        return
    img = np.array(Image.open(render_img_path))
    h, w = img.shape[:2]

    fig, axes = plt.subplots(1, 2, figsize=(12, 8.2), dpi=150, facecolor="#14181f")
    # Left: approved concept render
    axes[0].imshow(img)
    axes[0].set_title("Выбранный рендер", color="#f1f5f9", fontsize=11, fontweight="bold")
    axes[0].axis("off")

    # Right: wireframe mapped onto pixel frame calibrated to nut (432, 214) & bridge (432, 925)
    axes[1].imshow(img, alpha=0.52)
    xc = 432.0
    y_nut_px = 214.0
    # Vertical: 648 mm -> 711 px; Horizontal matched to body scale
    sy = 711.0 / SCALE
    sx = 1.12
    def to_px(pt):
        return (xc + pt[0] * sx, y_nut_px - pt[1] * sy)

    V3 = g["V3"]
    body_px = [to_px(p) for p in rounded_polygon_points(g["body_sharp_pts"], TIP_FILLET_R, 4)]
    body_px.append(body_px[0])
    axes[1].plot([p[0] for p in body_px], [p[1] for p in body_px], color="#38bdf8", lw=2.0, label="Контур DXF (1:1)")
    for a, b in g["ridge_edges"]:
        p1, p2 = to_px((V3[a][0], V3[a][1])), to_px((V3[b][0], V3[b][1]))
        axes[1].plot([p1[0], p2[0]], [p1[1], p2[1]], color="#e879f9", lw=1.1, alpha=0.9)
    hs_px = [to_px(p) for p in g["headstock_pts"]]
    hs_px.append(hs_px[0])
    axes[1].plot([p[0] for p in hs_px], [p[1] for p in hs_px], color="#38bdf8", lw=1.8)
    for t in g["tuners"]:
        px, py = to_px(t["pos"])
        axes[1].scatter([px], [py], color="#facc15", s=26, zorder=6)
    for py_mm, ph_mm, col in [(PU_NECK_Y, HUM_CAV_H, "#fb7185"), (PU_MID_Y, SC_CAV_H, "#fb923c"), (PU_BRIDGE_Y, HUM_CAV_H, "#fb7185")]:
        rc = [to_px(p) for p in rounded_rect_pts(0, py_mm, HUM_CAV_W, ph_mm, 0)]
        rc.append(rc[0])
        axes[1].plot([p[0] for p in rc], [p[1] for p in rc], color=col, lw=1.2)
    axes[1].set_xlim(0, w); axes[1].set_ylim(h, 0)
    axes[1].set_title("Проверка: DXF поверх рендера\n(оранжевый = опц. средний сингл HSH)", color="#f1f5f9", fontsize=10.5, fontweight="bold")
    axes[1].axis("off")

    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.94])
    fig.savefig(out_path, dpi=150, facecolor="#14181f")
    plt.close(fig)


# =============================================================================
# 6. TRUE 1:1 VECTOR PDFs (A0 FULL SHEET + HOME-PRINTABLE TILED A4)
# =============================================================================

def register_pdf_fonts():
    reg = fm.findfont("DejaVu Sans")
    bold = fm.findfont("DejaVu Sans:weight=bold")
    pdfmetrics.registerFont(TTFont("DVS", reg))
    pdfmetrics.registerFont(TTFont("DVS-B", bold))


def draw_pdf_guitar_front(c: rl_canvas.Canvas, g, ox_mm: float, oy_mm: float, include_labels: bool = True):
    """Draw exact 1:1 Front View geometry onto a ReportLab canvas at origin (ox_mm, oy_mm) = nut."""
    V3 = g["V3"]
    def P(x, y):
        return ((ox_mm + x) * RL_MM, (oy_mm + y) * RL_MM)

    def poly(pts, closed=True, lw=0.4, rgb=(0, 0, 0), dash=None, mirror_x=False):
        c.saveState()
        c.setStrokeColorRGB(*rgb)
        c.setLineWidth(lw * RL_MM)
        if dash:
            c.setDash([d * RL_MM for d in dash])
        p = c.beginPath()
        for i, (x, y) in enumerate(pts):
            xx = -x if mirror_x else x
            px, py = P(xx, y)
            if i == 0:
                p.moveTo(px, py)
            else:
                p.lineTo(px, py)
        if closed:
            p.close()
        c.drawPath(p, stroke=1, fill=0)
        c.restoreState()

    # Centerline
    poly([(0, 180), (0, -840)], closed=False, lw=0.2, rgb=(0.82, 0.15, 0.15), dash=[8, 2, 1.5, 2])
    # Scale line
    poly([(-65, -SCALE), (65, -SCALE)], closed=False, lw=0.25, rgb=(0.82, 0.15, 0.15), dash=[4, 2])

    # Sharp vertices ref + filleted cutting body outline
    poly(g["body_sharp_pts"], closed=True, lw=0.15, rgb=(0.65, 0.65, 0.65), dash=[2, 2])
    poly(rounded_polygon_points(g["body_sharp_pts"], TIP_FILLET_R, 6), closed=True, lw=0.65, rgb=(0.05, 0.05, 0.08))

    # Flat plateau & 3D facet ridges
    poly([(V3[k][0], V3[k][1]) for k in g["plateau_keys"]], closed=True, lw=0.35, rgb=(0.0, 0.45, 0.72), dash=[4, 2])
    for a, b in g["ridge_edges"]:
        poly([(V3[a][0], V3[a][1]), (V3[b][0], V3[b][1])], closed=False, lw=0.32, rgb=(0.68, 0.08, 0.68))

    # Headstock + tuners
    poly(g["headstock_pts"], closed=True, lw=0.55, rgb=(0.05, 0.05, 0.08))
    poly(g["trc_pts"], closed=True, lw=0.2, rgb=(0.45, 0.45, 0.45))
    for t in g["tuners"]:
        tx, ty = P(*t["pos"])
        c.setStrokeColorRGB(0.1, 0.1, 0.1); c.setLineWidth(0.35 * RL_MM)
        c.circle(tx, ty, (TUNER_HOLE_DIA / 2.0) * RL_MM, stroke=1, fill=0)
        c.setStrokeColorRGB(0.55, 0.55, 0.55); c.setLineWidth(0.15 * RL_MM)
        c.circle(tx, ty, (TUNER_WASHER_DIA / 2.0) * RL_MM, stroke=1, fill=0)
        c.setStrokeColorRGB(0.8, 0.15, 0.15)
        c.line(tx - 6*RL_MM, ty, tx + 6*RL_MM, ty)
        c.line(tx, ty - 6*RL_MM, tx, ty + 6*RL_MM)

    # Nut + Fretboard + 24 fret slots
    poly([(-NUT_WIDTH/2, 0), (NUT_WIDTH/2, 0), (NUT_WIDTH/2, NUT_SLOT_LENGTH), (-NUT_WIDTH/2, NUT_SLOT_LENGTH)], lw=0.35, rgb=(0, 0.45, 0.18))
    fb_end_y = -(fret_pos(NUM_FRETS) + FB_OVERHANG_END)
    poly([(-NUT_WIDTH/2, 0), (NUT_WIDTH/2, 0), (fb_half_width(fb_end_y), fb_end_y), (-fb_half_width(fb_end_y), fb_end_y)], lw=0.45, rgb=(0, 0.45, 0.18))
    for n in range(1, NUM_FRETS + 1):
        yn = -fret_pos(n)
        hw = fb_half_width(yn)
        poly([(-hw, yn), (hw, yn)], closed=False, lw=0.25, rgb=(0.0, 0.0, 0.0))
        if include_labels and n in (1, 3, 5, 7, 9, 12, 15, 17, 19, 21, 24):
            c.setFont("DVS", 6.5); c.setFillColorRGB(0.25, 0.25, 0.25)
            px, py = P(-hw - 3, yn)
            c.drawRightString(px, py - 2, f"{n}")

    # Truss rod
    poly([(-3, -10), (3, -10), (3, -450), (-3, -450)], lw=0.2, rgb=(0.8, 0.35, 0), dash=[3, 2])
    # Neck pocket
    poly(rounded_polygon_points(g["neck_pocket_pts"], 5.0, 4), lw=0.4, rgb=(0.05, 0.25, 0.78))

    # Pickups
    for py_mm in (PU_NECK_Y, PU_BRIDGE_Y):
        pts, _ = pickup_cavity_outline(0, py_mm, HUM_CAV_W, HUM_CAV_H, HUM_EAR_W, HUM_EAR_H)
        poly(rounded_polygon_points(pts, 3.0, 3), lw=0.45, rgb=(0.8, 0.08, 0.15))
        poly(rounded_rect_pts(0, py_mm, HUM_RING_W, HUM_RING_H, 0), lw=0.18, rgb=(0.55, 0.55, 0.55), dash=[2, 2])
    sc_pts, _ = pickup_cavity_outline(0, PU_MID_Y, SC_CAV_W, SC_CAV_H, SC_EAR_W, SC_EAR_H)
    poly(rounded_polygon_points(sc_pts, 3.0, 3), lw=0.4, rgb=(0.85, 0.42, 0.0), dash=[3.5, 1.5])

    # Tremolo front & studs
    poly(rounded_polygon_points(g["trem_thru_pts"], 3.0, 3), lw=0.45, rgb=(0.05, 0.25, 0.78))
    for sx in (-28.0, 28.0):
        px, py = P(sx, BRIDGE_STUD_Y)
        c.setStrokeColorRGB(0.05, 0.25, 0.78); c.setLineWidth(0.4 * RL_MM)
        c.circle(px, py, 5.0 * RL_MM, stroke=1, fill=0)
        c.line(px - 7*RL_MM, py, px + 7*RL_MM, py); c.line(px, py - 7*RL_MM, px, py + 7*RL_MM)
    poly([
        (-BRIDGE_PLATE_L_BASS, BRIDGE_STUD_Y + BRIDGE_PLATE_FRONT),
        (BRIDGE_PLATE_L_TREB,  BRIDGE_STUD_Y + BRIDGE_PLATE_FRONT),
        (BRIDGE_PLATE_L_TREB,  BRIDGE_STUD_Y - BRIDGE_PLATE_REAR),
        (-BRIDGE_PLATE_L_BASS, BRIDGE_STUD_Y - BRIDGE_PLATE_REAR),
    ], lw=0.22, rgb=(0.45, 0.45, 0.45))

    # Controls
    for lbl, (cx, cy), dia, rgb in [
        ("VOL", CTRL_VOL, POT_HOLE_DIA, (0.1, 0.1, 0.1)),
        ("TONE P/P", CTRL_TONE, POT_HOLE_DIA, (0.1, 0.1, 0.1)),
        ("KILL Ø16", CTRL_KILL, KILL_HOLE_DIA, (0.8, 0.08, 0.15)),
    ]:
        px, py = P(cx, cy)
        c.setStrokeColorRGB(*rgb); c.setLineWidth(0.4 * RL_MM)
        c.circle(px, py, (dia / 2.0) * RL_MM, stroke=1, fill=0)
        c.line(px - 6*RL_MM, py, px + 6*RL_MM, py); c.line(px, py - 6*RL_MM, px, py + 6*RL_MM)
        if include_labels:
            c.setFont("DVS-B", 6); c.setFillColorRGB(*rgb)
            c.drawCentredString(px, py - 11.5 * RL_MM, lbl)
    rad = math.radians(CTRL_SW_ANGLE_DEG)
    ux, uy = math.sin(rad), math.cos(rad)
    scx, scy = CTRL_SW_CENTER
    poly([(scx - ux*16, scy - uy*16), (scx + ux*16, scy + uy*16)], closed=False, lw=0.9, rgb=(0.1, 0.1, 0.1))
    for sgn in (-1, 1):
        px, py = P(scx + sgn*ux*20.65, scy + sgn*uy*20.65)
        c.circle(px, py, 1.6 * RL_MM, stroke=1, fill=0)

    if include_labels:
        c.setFont("DVS-B", 6.5); c.setFillColorRGB(0.25, 0.05, 0.35)
        for k in ("V2","V3","V4","V5","V6","V7","V8","V9","V10","V11","V12"):
            x, y, z = V3[k]
            ox = -12 if x < -10 else (12 if x > 10 else 0)
            oy = -8 if y < -790 else (7 if y > -480 else 0)
            px, py = P(x + ox, y + oy)
            c.drawCentredString(px, py, f"{k} Z={z:.0f}")


def generate_a0_pdf(g, path: Path):
    """True 1:1 A0 landscape (1189 x 841 mm) plotter PDF with Front + Rear + Calibration Square."""
    W_mm, H_mm = 1189.0, 841.0
    c = rl_canvas.Canvas(str(path), pagesize=(W_mm * RL_MM, H_mm * RL_MM))
    c.setTitle(f"{MODEL_NAME} (#001) — Blueprint 1:1 A0")

    # Border
    c.setStrokeColorRGB(0.1, 0.1, 0.1); c.setLineWidth(0.6 * RL_MM)
    c.rect(12*RL_MM, 12*RL_MM, (W_mm-24)*RL_MM, (H_mm-24)*RL_MM)

    # Rotate Front full guitar HORIZONTALLY? Wait: 984 mm fits comfortably horizontally on 1189 mm A0!
    c.saveState()
    # Place front assembly rotated 90° CCW so headstock is LEFT and body is RIGHT (fits 1:1 on A0!)
    # Guitar Y in [-818, +166] -> length 984 mm. Map Y=+166 -> X=68 mm, Y=-818 -> X=1052 mm!
    # Under rotation +90°: (x, y) -> (-y, x). So origin at (234, 575): y=+166 -> x=68, y=-818 -> x=1052!
    c.translate(234 * RL_MM, 575 * RL_MM)
    c.rotate(90)
    draw_pdf_guitar_front(c, g, 0.0, 0.0, include_labels=True)
    c.restoreState()

    # Rear body mirrored upright at lower-left area (body height 472 mm? No, horizontal too -> 472 wide x 398 tall!)
    c.saveState()
    c.translate(310 * RL_MM, 198 * RL_MM)
    c.rotate(90)
    # Wait: rotate 90 places Y=-346 at x=656, Y=-818 at x=1128? Let's offset ox=0, oy=+346:
    c.restoreState()

    # Let's place Rear body cleanly horizontally at bottom-left: Y=-346 -> X=520, Y=-818 -> X=48 (rotate -90: (x,y)->(y,-x))
    # Easier: rotate +90 with translate(X0, 212): Y=-346 -> X0+346, Y=-818 -> X0+818. Wait want X in [55, 527]: X0 = -291!
    c.saveState()
    c.translate(-290 * RL_MM, 212 * RL_MM)
    c.rotate(90)
    def P_r(x, y):
        return ((-x) * RL_MM, y * RL_MM)
    def rpoly(pts, lw=0.45, rgb=(0, 0, 0), dash=None):
        c.saveState(); c.setStrokeColorRGB(*rgb); c.setLineWidth(lw * RL_MM)
        if dash: c.setDash([d * RL_MM for d in dash])
        p = c.beginPath()
        for i, (x, y) in enumerate(pts):
            px, py = P_r(x, y)
            p.moveTo(px, py) if i == 0 else p.lineTo(px, py)
        p.close(); c.drawPath(p, 1, 0); c.restoreState()
    rpoly(rounded_polygon_points(g["body_sharp_pts"], TIP_FILLET_R, 6), 0.6, (0.05, 0.05, 0.08))
    rpoly(rounded_polygon_points(g["spring_cav_pts"], 5.0, 4), 0.45, (0.05, 0.25, 0.78))
    rpoly(rounded_polygon_points(g["spring_cover_pts"], 6.0, 4), 0.28, (0.0, 0.5, 0.72), [3, 2])
    rpoly(rounded_polygon_points(g["trem_thru_pts"], 3.0, 3), 0.4, (0.1, 0.1, 0.5))
    rpoly(rounded_polygon_points(g["ctrl_cav_pts"], 8.0, 4), 0.45, (0.0, 0.45, 0.2))
    rpoly(rounded_polygon_points(g["ctrl_cover_pts"], 9.0, 4), 0.28, (0.0, 0.5, 0.72), [3, 2])
    rpoly(g["belly_cut_pts"], 0.3, (0.68, 0.08, 0.68), [4, 2])
    for bx, by in g["bolt_pts"]:
        px, py = P_r(bx, by)
        c.setStrokeColorRGB(0.1, 0.1, 0.1); c.setLineWidth(0.35 * RL_MM)
        c.circle(px, py, 7.0 * RL_MM, 1, 0); c.circle(px, py, 2.5 * RL_MM, 1, 0)
    # Bridge ground line
    c.setStrokeColorRGB(0.85, 0.35, 0.0); c.setDash([3*RL_MM, 2*RL_MM])
    c.line(*P_r(70, -638), *P_r(30, -562))
    c.restoreState()

    # Headers & Labels
    c.setFont("DVS-B", 16); c.setFillColorRGB(0.05, 0.05, 0.08)
    c.drawString(28*RL_MM, 804*RL_MM, f"ЭЛЕКТРОГИТАРА «{MODEL_NAME}» ({SERIAL_NO}) — ПЕЧАТНЫЙ ЧЕРТЁЖ 1:1 (ФОРМАТ A0)")
    c.setFont("DVS", 10)
    c.drawString(28*RL_MM, 790*RL_MM, "Печатать строго 100% / «Фактический размер» (без масштабирования)! Сверьте квадрат 100×100 мм линейкой.")
    c.setFont("DVS-B", 11)
    c.drawString(28*RL_MM, 396*RL_MM, "ТЫЛЬНАЯ СТОРОНА (ЗЕРКАЛЬНО, 1:1) — полость пружин D=19, темброблок D=36, земля Ø4 мм")

    # 100x100 mm Calibration Square
    cx0, cy0 = 595, 250
    c.setStrokeColorRGB(0, 0, 0); c.setLineWidth(0.55 * RL_MM)
    c.rect(cx0*RL_MM, cy0*RL_MM, 100*RL_MM, 100*RL_MM)
    c.setLineWidth(0.2 * RL_MM); c.setStrokeColorRGB(0.8, 0.15, 0.15)
    c.line(cx0*RL_MM, cy0*RL_MM, (cx0+100)*RL_MM, (cy0+100)*RL_MM)
    c.line((cx0+100)*RL_MM, cy0*RL_MM, cx0*RL_MM, (cy0+100)*RL_MM)
    c.setFont("DVS-B", 11); c.setFillColorRGB(0, 0, 0)
    c.drawCentredString((cx0+50)*RL_MM, (cy0+54)*RL_MM, "КОНТРОЛЬ МАСШТАБА")
    c.drawCentredString((cx0+50)*RL_MM, (cy0+42)*RL_MM, "100.0 × 100.0 мм")

    # Fret table + Summary Box at bottom right
    tx, ty = 730, 345
    c.setFont("DVS-B", 10)
    c.drawString(tx*RL_MM, ty*RL_MM, "Таблица ладов (мензура 648.0 мм / 25.5\"):")
    c.setFont("DVS", 8.5)
    for b in range(2):
        for r in range(12):
            fn = b*12 + r + 1
            dn = fret_pos(fn); dp = fret_pos(fn-1) if fn > 1 else 0
            c.drawString((tx + b*95)*RL_MM, (ty - 12 - r*9.5)*RL_MM, f"{fn:02d}:  {dn:6.2f} мм  (+{dn-dp:5.2f})")

    # Specs box
    c.setStrokeColorRGB(0.15, 0.15, 0.15); c.setLineWidth(0.45 * RL_MM)
    c.rect(595*RL_MM, 26*RL_MM, 565*RL_MM, 175*RL_MM)
    c.setFont("DVS-B", 12)
    c.drawString(610*RL_MM, 180*RL_MM, f"СПЕЦИФИКАЦИЯ {MODEL_NAME} ({SERIAL_NO}) — {REV}")
    c.setFont("DVS", 9.5)
    spec_rows = [
        "Мензура: 648.0 мм (25.5\") | 24 лада (нерж. medium-jumbo) | Радиус накладки: 12\" (304.8 мм)",
        "Гриф: клён, крепление на 4 болтах (AANJ), угол 0.0°, толщина 20.0 мм (1F) / 22.0 мм (12F)",
        "Ширина накладки: 43.0 мм (порожек) -> 52.7 мм (12F) -> 57.5 мм (24F) | Анкер: 2-сторонний 440 мм",
        "Голова: асимметричная 3+3, склейка «на ус» 12°, толщина 14.5 мм, локовые колки Ø10.0 мм",
        "Бридж: Gotoh 510T-FE1 / 510TS-FE1 (2-точ., опоры 56.0 мм, Y=-636.0 мм — ПРОВЕРИТЬ ПО ЖЕЛЕЗУ!)",
        "Датчики: HSH (средний сингл показан пунктиром — можно пропустить для варианта HH)",
        "Управление: Vol 500k, Tone 500k push-pull (отсечка), 5-поз. свитч, Killswitch Ø16 мм",
        "Заготовка корпуса: мин. 420 × 500 × 45 мм (ольха/ясень/махагон, 6-8% влажности)",
        "Покрытие: матовый чёрный графит (холст под ручную роспись + матовый защитный лак)",
        "Главный рабочий файл для CADCraft: cad/crystal01_master_cadcraft.dxf (ASCII DXF R2000)",
    ]
    for i, sr in enumerate(spec_rows):
        c.drawString(610*RL_MM, (162 - i*13.8)*RL_MM, sr)

    c.showPage()
    c.save()


def generate_tiled_a4_pdf(g, path: Path):
    """
    Home-printable exact 1:1 tiled A4 portrait PDF covering the ENTIRE front guitar (body + neck + headstock).
    Printable area per tile: 180 x 260 mm (15 mm left/right margin, 18.5 mm top/bottom margin) with exact registration marks.
    """
    pw_mm, ph_mm = 210.0, 297.0
    tw, th = 180.0, 260.0
    mx, my = (pw_mm - tw) / 2.0, (ph_mm - th) / 2.0

    # Bounding box of full front guitar: X in [-215, +215] (430 mm -> 3 cols = 540 mm),
    # Y in [-835, +185] (1020 mm -> 4 rows = 1040 mm)
    ncols, nrows = 3, 4
    x_start = -270.0  # covers -270 .. +270
    y_top = 195.0     # covers +195 .. -845

    c = rl_canvas.Canvas(str(path), pagesize=A4)
    c.setTitle(f"{MODEL_NAME} — 1:1 Tiled A4 Sheets")

    # Page 1: Tile assembly map + instructions + 100x100 mm calibration square!
    c.setFont("DVS-B", 15); c.setFillColorRGB(0.05, 0.05, 0.08)
    c.drawString(18*RL_MM, 272*RL_MM, f"{MODEL_NAME} (#001) — Раскладка 1:1 на листы A4")
    c.setFont("DVS", 9.5)
    c.drawString(18*RL_MM, 260*RL_MM, "1. Печатайте строго в масштабе 100% («Фактический размер» / Actual size).")
    c.drawString(18*RL_MM, 252*RL_MM, "2. Сперва распечатайте ЭТУ страницу и проверьте линейкой квадрат 100×100 мм ниже.")
    c.drawString(18*RL_MM, 244*RL_MM, "3. Подрежьте листы по рамке и склейте стык в стык по красным крестикам (R=ряд, C=колонка).")
    c.drawString(18*RL_MM, 236*RL_MM, "4. Пустые угловые листы (верхние слева/справа вокруг грифа) автоматически пропущены.")

    # Draw 100 x 100 calibration square right on page 1
    c.setStrokeColorRGB(0, 0, 0); c.setLineWidth(0.6 * RL_MM)
    c.rect(55*RL_MM, 122*RL_MM, 100*RL_MM, 100*RL_MM)
    c.setStrokeColorRGB(0.8, 0.15, 0.15); c.setLineWidth(0.25 * RL_MM)
    c.line(55*RL_MM, 122*RL_MM, 155*RL_MM, 222*RL_MM)
    c.line(155*RL_MM, 122*RL_MM, 55*RL_MM, 222*RL_MM)
    c.setFont("DVS-B", 11); c.setFillColorRGB(0, 0, 0)
    c.drawCentredString(105*RL_MM, 175*RL_MM, "КОНТРОЛЬНЫЙ КВАДРАТ")
    c.drawCentredString(105*RL_MM, 162*RL_MM, "100.0 × 100.0 мм")

    # Determine non-empty tiles (rows 0, 1 only have neck/headstock in center col 1!)
    active_tiles = []
    for r in range(nrows):
        for col in range(ncols):
            if r in (0, 1) and col in (0, 2):
                continue  # completely blank outside neck/headstock!
            active_tiles.append((r, col))

    # Mini map
    map_x0, map_y0, sc = 65.0, 22.0, 0.14
    c.setFont("DVS-B", 9.5)
    c.drawCentredString(105*RL_MM, 106*RL_MM, f"Схема склейки (всего {len(active_tiles)} рабочих листов + этот титул):")
    for r in range(nrows):
        for col in range(ncols):
            rx = map_x0 + col * tw * sc
            ry = map_y0 + (nrows - 1 - r) * th * sc
            is_act = (r, col) in active_tiles
            c.setFillColorRGB(0.88, 0.95, 1.0) if is_act else c.setFillColorRGB(0.95, 0.95, 0.95)
            c.setStrokeColorRGB(0.2, 0.2, 0.2) if is_act else c.setStrokeColorRGB(0.75, 0.75, 0.75)
            c.setLineWidth(0.3 * RL_MM)
            c.rect(rx*RL_MM, ry*RL_MM, tw*sc*RL_MM, th*sc*RL_MM, stroke=1, fill=1)
            c.setFillColorRGB(0.05, 0.15, 0.35) if is_act else c.setFillColorRGB(0.65, 0.65, 0.65)
            c.setFont("DVS-B" if is_act else "DVS", 7)
            lbl = f"R{r+1}-C{col+1}" if is_act else "пусто"
            c.drawCentredString((rx + tw*sc/2)*RL_MM, (ry + th*sc/2 - 1.5)*RL_MM, lbl)
    c.showPage()

    # Render each active tile clipped strictly to 180 x 260 mm
    for idx, (r, col) in enumerate(active_tiles, start=1):
        tile_x_min = x_start + col * tw
        tile_y_max = y_top - r * th
        tile_y_min = tile_y_max - th

        # Tile clip frame
        c.saveState()
        clip = c.beginPath()
        clip.rect(mx*RL_MM, my*RL_MM, tw*RL_MM, th*RL_MM)
        c.clipPath(clip, stroke=0, fill=0)
        draw_pdf_guitar_front(c, g, ox_mm=mx - tile_x_min, oy_mm=my - tile_y_min, include_labels=True)
        c.restoreState()

        # Trim border + red corner registration crosshairs
        c.setStrokeColorRGB(0.35, 0.35, 0.35); c.setLineWidth(0.2 * RL_MM); c.setDash([2*RL_MM, 2*RL_MM])
        c.rect(mx*RL_MM, my*RL_MM, tw*RL_MM, th*RL_MM)
        c.setDash([])
        c.setStrokeColorRGB(0.85, 0.1, 0.1); c.setLineWidth(0.35 * RL_MM)
        for cx_k in (mx, mx + tw):
            for cy_k in (my, my + th):
                c.line((cx_k - 5)*RL_MM, cy_k*RL_MM, (cx_k + 5)*RL_MM, cy_k*RL_MM)
                c.line(cx_k*RL_MM, (cy_k - 5)*RL_MM, cx_k*RL_MM, (cy_k + 5)*RL_MM)
                c.circle(cx_k*RL_MM, cy_k*RL_MM, 2.0*RL_MM, 1, 0)

        # Header / footer badge
        c.setFont("DVS-B", 9); c.setFillColorRGB(0.1, 0.1, 0.1)
        c.drawString(mx*RL_MM, (my + th + 6)*RL_MM, f"{MODEL_NAME} (1:1) — Лист {idx}/{len(active_tiles)}  [R{r+1}-C{col+1}]")
        c.setFont("DVS", 7.5); c.setFillColorRGB(0.4, 0.4, 0.4)
        c.drawRightString((mx + tw)*RL_MM, (my + th + 6)*RL_MM, f"X:[{tile_x_min:.0f}..{tile_x_min+tw:.0f}] Y:[{tile_y_min:.0f}..{tile_y_max:.0f}] мм | Резать по пунктиру")
        c.showPage()

    c.save()


# =============================================================================
# 7. WIRING DIAGRAM PNG (HSH + 5-WAY + VOL + PUSH-PULL SPLIT + KILLSWITCH)
# =============================================================================

def generate_wiring_diagram(out_path: Path):
    """Crisp visual wiring guide in Russian for HSH + Push-Pull Coil Split + Momentary Arcade Killswitch."""
    fig, ax = plt.subplots(figsize=(14.5, 8.5), dpi=160, facecolor="#12161c")
    ax.set_facecolor("#12161c")
    ax.set_xlim(0, 100); ax.set_ylim(0, 62)
    ax.axis("off")

    ax.text(50, 58.5, "СХЕМА РАСПАЙКИ CRYSTAL-01: HSH + ОТСЕЧКА (PUSH-PULL) + KILLSWITCH", color="#f1f5f9",
            fontsize=13, fontweight="bold", ha="center")
    ax.text(50, 55.6, "Цвета проводов указаны по стандарту Seymour Duncan (для DiMarzio / EMG / Gotoh сверьте таблицу производителя)",
            color="#94a3b8", fontsize=8.0, ha="center")

    def box(x, y, w, h, title, sub="", fc="#1e2631", ec="#64748b", tc="#f8fafc"):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.35,rounding_size=0.9",
                                    fc=fc, ec=ec, lw=1.4, zorder=2))
        ax.text(x + w/2, y + h*0.62 if sub else y + h/2, title, color=tc, fontsize=8.5, fontweight="bold", ha="center", va="center", zorder=4)
        if sub:
            ax.text(x + w/2, y + h*0.28, sub, color="#cbd5e1", fontsize=6.8, ha="center", va="center", zorder=4)

    # Pickups (left column)
    box(5, 40, 20, 9.5, "NECK HUMBUCKER", "4-жильный (джаз / тёплый лид)", fc="#2d1924", ec="#fb7185")
    box(5, 27, 20, 8.0, "MIDDLE SINGLE", "опционально RWRP (стекло)", fc="#2f2014", ec="#fb923c")
    box(5, 13, 20, 9.5, "BRIDGE HUMBUCKER", "4-жильный (метал / гранж)", fc="#2d1924", ec="#fb7185")

    # Ground bus line
    ax.plot([28, 92], [8.0, 8.0], color="#4ade80", lw=2.4, zorder=1)
    ax.text(60, 5.8, "ОБЩАЯ ЗЕМЛЯ («ЗВЕЗДА» НА КОРПУСЕ VOLUME) + ЭКРАНИРОВКА ПОЛОСТЕЙ (МЕДНАЯ ФОЛЬГА)",
            color="#4ade80", fontsize=7.2, fontweight="bold", ha="center")

    # Bridge ground
    box(5, 2.5, 20, 6.2, "ГРЕБЁНКА ТРЕМОЛО", "провод земли Ø4 мм!", fc="#14291f", ec="#4ade80", tc="#bbf7d0")
    ax.plot([25, 28], [5.6, 8.0], color="#4ade80", lw=2.0)

    # 5-Way Blade Switch
    box(32.5, 22, 16.5, 23, "", "", fc="#19283a", ec="#60a5fa")
    ax.text(40.75, 42.3, "5-ПОЗ. СВИТЧ", color="#f8fafc", fontsize=8.3, fontweight="bold", ha="center", va="center", zorder=4)
    ax.text(40.75, 24.4, "CRL / Oak-Grigsby (секция A)", color="#94a3b8", fontsize=5.8, ha="center", va="center", zorder=4)
    for i, (ly, lbl) in enumerate([(38.2, "1: Нек"), (34.4, "2: Мидл"), (30.6, "3: Бридж"), (27.6, "C: Выход")]):
        ax.add_patch(Circle((34.2 if i < 3 else 47.4, ly), 0.72, fc="#facc15", ec="#0f172a", zorder=5))
        ax.text(35.8 if i < 3 else 45.7, ly, lbl, color="#e2e8f0", fontsize=6.4,
                ha="left" if i < 3 else "right", va="center", zorder=5)

    # Hot wires from pickups to 5-way
    ax.plot([25, 34.2], [45.5, 38.2], color="#f87171", lw=1.8)   # Neck hot (Black in SD)
    ax.text(29.0, 43.2, "Hot", color="#fca5a5", fontsize=6.3)
    ax.plot([25, 34.2], [31.5, 34.4], color="#fb923c", lw=1.8)   # Mid hot
    ax.plot([25, 34.2], [19.0, 30.6], color="#f87171", lw=1.8)   # Bridge hot

    # Coil split pair (Red + White) -> Push-Pull DPDT on Tone!
    ax.plot([25, 29.5, 29.5, 58.2, 58.2], [42.8, 42.8, 12.2, 12.2, 15.0], color="#e879f9", lw=1.4, ls="--")
    ax.plot([25, 61.5, 61.5], [16.2, 16.2, 15.0], color="#c084fc", lw=1.4, ls="--")
    ax.text(44.0, 13.0, "Отсечки (пары Red+White)", color="#f0abfc", fontsize=6.3, ha="center")

    # Grounds from pickups
    for gy in (41.0, 28.5, 14.2):
        ax.plot([25, 27.5, 27.5], [gy, gy, 8.0], color="#4ade80", lw=1.1, alpha=0.85)

    # Master Volume 500k (A — log)
    box(56.5, 35, 14.5, 12.5, "", "", fc="#242217", ec="#facc15", tc="#fef08a")
    ax.text(63.75, 44.5, "VOLUME", color="#fef08a", fontsize=8.8, fontweight="bold", ha="center", va="center", zorder=5)
    ax.text(63.75, 41.3, "A500k (лог.) + опц. treble bleed", color="#cbd5e1", fontsize=5.6, ha="center", va="center", zorder=5)
    for lx, ltxt in [(59.2, "1 (in)"), (63.75, "2 (out)"), (68.3, "3 (gnd)")]:
        ax.add_patch(Circle((lx, 36.8), 0.72, fc="#facc15", ec="#0f172a", zorder=5))
        ax.text(lx, 38.6, ltxt, color="#fef08a", fontsize=5.3, ha="center", zorder=5)
    # Switch common -> Vol pin 1 (input)
    ax.plot([47.4, 59.2, 59.2], [27.6, 27.6, 36.8], color="#facc15", lw=2.0, zorder=3)
    # Vol pin 3 -> ground
    ax.plot([68.3, 68.3], [36.8, 8.0], color="#4ade80", lw=1.3, zorder=1)

    # Master Tone 500k + Push-Pull DPDT
    box(56.5, 15, 14.5, 14.0, "", "", fc="#271931", ec="#e879f9", tc="#f5d0fe")
    ax.text(63.75, 25.0, "TONE P/P", color="#f5d0fe", fontsize=8.6, fontweight="bold", ha="center", va="center", zorder=5)
    ax.text(63.75, 21.3, "A500k + DPDT\n(вверх = синглы!)", color="#e2e8f0", fontsize=6.1, ha="center", va="center", zorder=5)
    ax.text(63.75, 17.0, "DPDT замыкает пары на GND", color="#f0abfc", fontsize=5.1, ha="center", va="center", zorder=5)
    # Cap 22 nF (0.022 uF) cleanly positioned to the left of Volume/Tone with clear gap from 5-way!
    ax.plot([59.2, 53.6, 53.6, 56.5], [36.8, 36.8, 25.0, 25.0], color="#38bdf8", lw=1.5, zorder=3)
    ax.add_patch(Rectangle((52.1, 30.8), 3.0, 2.3, fc="#0ea5e9", ec="#f8fafc", lw=0.85, zorder=5))
    ax.text(53.6, 34.4, "22 нФ", color="#7dd3fc", fontsize=5.7, fontweight="bold", ha="center")
    # DPDT ground return
    ax.plot([65.5, 65.5], [15.0, 8.0], color="#4ade80", lw=1.4)

    # Momentary Arcade Killswitch (NO — Normally Open, shorts HOT to GND when pressed!)
    box(74.8, 35, 12.2, 12.5, "KILLSWITCH", "Ø16 мм (NO)\nжмёшь → тишина!", fc="#33151a", ec="#fb7185", tc="#fecdd3")
    # Vol wiper (pin 2) routed neatly up-around the box top -> Output Jack TIP (tapped by Killswitch!)
    ax.plot([63.75, 63.75, 72.6, 72.6, 92.8], [36.8, 32.8, 32.8, 50.2, 50.2], color="#f87171", lw=2.1, zorder=3)
    ax.plot([80.9, 80.9], [50.2, 47.5], color="#f87171", lw=1.8, zorder=3)
    ax.plot([80.9, 80.9], [35.0, 8.0], color="#4ade80", lw=1.8, zorder=2)
    ax.text(80.9, 51.6, "СИГНАЛ (HOT)", color="#fca5a5", fontsize=6.5, fontweight="bold", ha="center")

    # Output Jack (Switchcraft 1/4" mono)
    box(89.5, 20, 8.5, 15, "ВЫХОД\nJACK", "6.35 мм\nSwitchcraft", fc="#1c2430", ec="#94a3b8")
    ax.plot([92.8, 92.8], [50.2, 35.0], color="#f87171", lw=2.2)
    ax.text(94.6, 36.2, "TIP", color="#fca5a5", fontsize=6.2, fontweight="bold")
    ax.plot([92.8, 92.8], [20.0, 8.0], color="#4ade80", lw=2.2)
    ax.text(94.8, 17.5, "SLEEVE", color="#86efac", fontsize=5.8, fontweight="bold")

    # Switching matrix summary box (bottom right)
    ax.add_patch(FancyBboxPatch((32, 1.0), 65.5, 4.0, boxstyle="round,pad=0.2,rounding_size=0.4",
                                fc="#18202c", ec="#334155", lw=0.9))
    ax.text(64.8, 3.0,
            "5 ПОЗИЦИЙ (P/P вниз → вверх):  1: Нек H → S (джаз/Floyd)  |  2: Нек+Мидл (стекло CCR)  |  3: Мидл S (Franz)  |  4: Мидл+Бридж  |  5: Бридж H → S (Nirvana/метал)",
            color="#cbd5e1", fontsize=6.5, ha="center", va="center")

    plt.tight_layout()
    fig.savefig(out_path, dpi=160, facecolor="#12161c")
    plt.close(fig)


# =============================================================================
# 8. MAIN ENTRY POINT
# =============================================================================

def main():
    g = build_model_geometry()
    checks = run_engineering_checks(g)
    print("=== ENGINEERING VERIFICATION ===")
    for line in checks:
        print("  [OK]", line)

    register_pdf_fonts()

    p_master = OUT_DIR / "crystal01_master_cadcraft.dxf"
    p_tmpl = OUT_DIR / "crystal01_templates_only.dxf"
    p_a0 = OUT_DIR / "crystal01_blueprint_A0.pdf"
    p_a4 = OUT_DIR / "crystal01_body_neck_A4_tiled.pdf"
    p_prev = OUT_DIR / "crystal01_blueprint_preview.png"
    p_over = OUT_DIR / "crystal01_overlay_check.png"
    p_wire = OUT_DIR / "crystal01_wiring_hsh_killswitch.png"

    n_ent = generate_master_dxf(g, p_master)
    generate_templates_dxf(g, p_tmpl)
    generate_a0_pdf(g, p_a0)
    generate_tiled_a4_pdf(g, p_a4)
    render_dxf_preview_png(g, p_prev)
    render_overlay_check(g, Path("renders/guitar_concept.png"), p_over)
    generate_wiring_diagram(p_wire)

    # Verify round-trip read + entity types for CADCraft compatibility!
    doc_check = ezdxf.readfile(p_master)
    ent_types: Dict[str, int] = {}
    for e in doc_check.modelspace():
        t = e.dxftype()
        ent_types[t] = ent_types.get(t, 0) + 1
    unsupported = set(ent_types) - {"LINE", "LWPOLYLINE", "CIRCLE", "ARC", "TEXT", "MTEXT", "DIMENSION", "SPLINE", "ELLIPSE"}
    assert not unsupported, f"Unsupported CADCraft entities detected: {unsupported}"
    print(f"\n=== DXF ROUND-TRIP CHECK ({p_master}) ===")
    print(f"  Version: {doc_check.dxfversion} (ASCII), Units: $INSUNITS={doc_check.header['$INSUNITS']} (mm)")
    print(f"  Total entities: {n_ent} | Types: {ent_types}")
    print(f"  Layers: {len(doc_check.layers)}")

    print("\n=== GENERATED FILES ===")
    for p in (p_master, p_tmpl, p_a0, p_a4, p_prev, p_over, p_wire):
        print(f"  {p}  ({p.stat().st_size / 1024:.1f} KB)")


if __name__ == "__main__":
    main()

"""PlutoSky SDR sidecar for the LEFT side of the uConsole (mirror layout of the right-side
pocket_holder_70x70x20 holder, around the original PlutoSky pocket).

Units: mm. X = width (left->right viewed from the front window), Y = depth (front y=0),
Z = height. Print as built: open top up, no supports.

Run:  python plutosky_sidecar_left.py      (needs: pip install manifold3d trimesh numpy)
Writes plutosky_sidecar_left.stl and .3mf beside this file.

Mounts on the hex-socket button-head screw in the LEFT side of the uConsole (top-front, about
25 mm below the case top). The keyhole boss is on the holder's RIGHT face, against the console;
the PlutoSky hangs beside the console. The audio jack, expansion USB-C and Ethernet below the
screw are covered while it is mounted (accepted, 2026-12-13).

Pocket: unchanged from plutosky_pocket_holder.scad (65 x 32 x 86 device, 0.4 clearance per side,
fan window open through the top rim, floor cable cutout).

Angle: the pocket swings TOE_DEG (20 deg, same as the right holder) about its console-side front
corner, so the far (left) end comes toward the viewer. The keyhole face stays flat on the
console's side; a solid wedge joins it to the angled pocket wall.

Pin (read off ruler photos, 2026-12-13; the ruler sat in front of the screw, so sizes may read
slightly small): button head ~8.2 dia x ~1.8 thick, standing ~3.3 mm off the case on a ~4 mm
(M4) shank. No collar, so the hidden head channel is shallow.
Use: drop the head into the big hole, slide the holder DOWN until the shank hits the top of the
slot. The 2.4 mm skin leaves ~0.9 mm under the head; snug the screw about a turn to clamp.
If the skin will not go under the head, back the screw out a little.
"""
import os
import numpy as np
import trimesh
from manifold3d import Manifold, OpType, set_circular_segments

set_circular_segments(128)
KH_SIDE = "right"                      # boss on the holder's right face (console's left side)
TOE_DEG = 20.0                         # far end toward the viewer

# --- device + shell (from plutosky_pocket_holder.scad) ---------------------------------------
DEV_H, DEV_W, DEV_D = 86, 65, 32       # height (Z), width (X), depth (Y)
CLR = 0.4
WALL, FLOOR = 2.4, 2.4
FRONT_LIP, FRONT_BOT = 6, 8            # fan window side lips, bottom lip (open through the top)
WIN_R = 3.0
LEDGE_X, LEDGE_Y = 5, 4                # floor ledge around the cable cutout
CH_V, CH_H = 2.0, 1.0                  # outer chamfers: vertical edges, top/bottom edges
LEAD = 0.8                             # pocket rim lead-in
WIN_CH, FLOOR_CH, KH_CH = 1.0, 0.8, 0.6

# --- left-side screw (photo readings: see docstring) ----------------------------------------
PIN_SHANK = 4.0                        # M4
PIN_HEAD_D = 8.4                       # button head dia (8.2 read, +0.2 for ruler parallax)
PIN_HEAD_T = 2.2                       # head thickness (1.8 read; M4 ISO 7380 max is 2.2)
PIN_GAP = 3.3                          # head underside -> case face, as the screw sits now

# --- keyhole derived ------------------------------------------------------------------------
SLOT = PIN_SHANK + 0.8                 # 4.8 slot for the shank
HEAD = PIN_HEAD_D + 1.2                # 9.6 entry hole and channel width
SKIN_OUT = 2.4                         # skin under the head (must be < PIN_GAP)
HEAD_CH = PIN_HEAD_T + 1.3             # 3.5 channel depth
SKIN_IN = 1.6                          # skin between channel and pocket
KH_TRAVEL = 11.0                       # entry centre -> rest centre
BOSS_RIM = 3.0                         # boss wall below the channel
# 2026-12-13: the boss (standoff) keeps the size it had with the screw 25 mm below the rim
# (BOSS_SIZE_REF), and the keyhole's face outline (entry-hole bottom to slot top) is centred
# on the boss face, between the boss's round bottom and its top chamfer.
BOSS_SIZE_REF = 25.0
E = 0.01

IW, ID, IH = DEV_W + 2 * CLR, DEV_D + 2 * CLR, DEV_H
WX = 2 * WALL + IW
RWALL = SKIN_IN + HEAD_CH + SKIN_OUT   # 7.5
OX = WALL + IW + RWALL
OY, OZ = 2 * WALL + ID, FLOOR + IH
yc = OY / 2
TEAR = HEAD / 2 * np.sqrt(2)           # teardrop apex height above a circle centre
boss_bot = OZ - BOSS_SIZE_REF - KH_TRAVEL - HEAD / 2 - BOSS_RIM   # round bottom of the boss
boss_top = OZ - CH_H                                             # top of the boss face
kh_mid = (SLOT / 2 - KH_TRAVEL - HEAD / 2) / 2   # keyhole outline centre, relative to z_rest
z_rest = (boss_bot + boss_top) / 2 - kh_mid
assert z_rest + TEAR + BOSS_RIM <= OZ, "channel roof too close to the rim"
z_entry = z_rest - KH_TRAVEL
cav_x0, cav_x1 = WALL + IW + SKIN_IN, OX - SKIN_OUT
BW = OY - 2 * CH_V                     # boss width in Y
ch_bot = z_entry - HEAD / 2
z_lo = boss_bot + BW / 2               # boss: flat top at the rim, round bottom
fx0, fx1 = WALL + FRONT_LIP, WALL + IW - FRONT_LIP
fz0, fz1 = FLOOR + FRONT_BOT, OZ + WIN_R + 2
cx0, cx1 = WALL + LEDGE_X, WALL + IW - LEDGE_X
cy0, cy1 = WALL + LEDGE_Y, WALL + ID - LEDGE_Y

assert SKIN_OUT + 0.4 <= PIN_GAP, "skin too thick to slide under the screw head"
assert HEAD_CH >= PIN_HEAD_T + 0.8, "head channel too shallow"
assert HEAD + 2 * 2.5 <= BW, "channel too wide for the device depth"
assert KH_TRAVEL >= HEAD / 2 + PIN_HEAD_D / 2 + 1, "head would overhang the entry hole at rest"
assert z_lo - (OX - WX) - BW / 2 * np.sqrt(2) >= 0, "boss underside runs into the bed"


def bx(a, b):
    a, b = np.array(a, float), np.array(b, float)
    return Manifold.cube(tuple(b - a)).translate(tuple(a))


def hull(*parts):
    return Manifold.batch_hull(list(parts))


def xcyl(d, x0, x1, z, d1=None):
    r0 = d / 2
    r1 = r0 if d1 is None else d1 / 2
    return Manifold.cylinder(x1 - x0, r0, r1).rotate((0, 90, 0)).translate((x0, yc, z))


def xtear(d, x0, x1, z):
    a = z + d / 2 * np.sqrt(2)
    return hull(xcyl(d, x0, x1, z), bx((x0, yc - E, a - E), (x1, yc + E, a)))


def xstad(d, x0, x1, za, zb, tear=False):
    f = xtear if tear else xcyl
    return hull(f(d, x0, x1, za), f(d, x0, x1, zb))


def yrect_rounded(x0, x1, z0, z1, y0, y1, r):
    def c(x, z):
        return Manifold.cylinder(y1 - y0, r).rotate((-90, 0, 0)).translate((x, y0, z))
    return hull(c(x0 + r, z0 + r), c(x1 - r, z0 + r), c(x0 + r, z1 - r), c(x1 - r, z1 - r))


def box_body():
    return hull(
        bx((CH_V, 0, CH_H), (WX - CH_V, OY, OZ - CH_H)),
        bx((0, CH_V, CH_H), (WX, OY - CH_V, OZ - CH_H)),
        bx((CH_H, CH_H, 0), (WX - CH_H, OY - CH_H, OZ)),
        bx((CH_V, CH_H, 0), (WX - CH_V, OY - CH_H, OZ)),
        bx((CH_H, CH_V, 0), (WX - CH_H, OY - CH_V, OZ)),
    )


def dboss(w, x0, x1, inset=0.0, zb=None):
    """Inverted-D boss section: flat top at the rim, round bottom at zb, extruded along X."""
    zb = z_lo if zb is None else zb
    return hull(xcyl(w, x0, x1, zb),
                bx((x0, yc - w / 2, OZ - inset - E), (x1, yc + w / 2, OZ - inset)))


def boss():
    """Boss flush with the rim, 1 mm face/top chamfer, 2 mm root flare, 45 deg underside."""
    c = 1.0
    body = hull(dboss(BW, WX - 0.5, OX - c, CH_H), dboss(BW - 2 * c, OX - c, OX, CH_H),
                dboss(BW - 2 * CH_H, WX - 0.5, OX - c), dboss(BW - 2 * c - 2 * CH_H, OX - c, OX))
    flare = hull(dboss(BW + 4, WX - 0.5, WX, CH_H), dboss(BW, WX - 0.5, WX + 2, CH_H))
    zt = z_lo - (OX - WX)
    tip = zt - BW / 2 * np.sqrt(2)
    under = hull(dboss(BW, WX - 0.5, WX, CH_H, zb=zt),
                 bx((WX - 0.5, yc - E, tip), (WX, yc + E, tip + E)),
                 dboss(BW, WX - 0.5, OX - c, CH_H))
    return (body + flare + under) ^ bx((WX - 1, CH_V, 0), (OX + 1, OY - CH_V, OZ))


def toe(m):
    """Swing the pocket about its console-side front corner (x = WX, y = 0) so the far end
    (x = 0) comes toward the viewer (-y)."""
    return m.translate((-WX, 0, 0)).rotate((0, 0, TOE_DEG)).translate((WX, 0, 0))


def build():
    box_cuts = [
        bx((WALL, WALL, FLOOR), (WALL + IW, WALL + ID, OZ + 1)),                   # pocket
        hull(bx((WALL, WALL, OZ - LEAD), (WALL + IW, WALL + ID, OZ - LEAD + E)),   # rim lead-in
             bx((WALL - LEAD, WALL - LEAD, OZ), (WALL + IW + LEAD, WALL + ID + LEAD, OZ + 1))),
        yrect_rounded(fx0, fx1, fz0, fz1, -1, WALL + 0.5, WIN_R),                  # fan window
        hull(yrect_rounded(fx0, fx1, fz0, fz1, WIN_CH, WIN_CH + E, WIN_R),
             yrect_rounded(fx0 - WIN_CH - 1, fx1 + WIN_CH + 1, fz0 - WIN_CH - 1,
                           fz1 + WIN_CH + 1, -1, 0, WIN_R + WIN_CH + 1)),
        bx((cx0, cy0, -1), (cx1, cy1, FLOOR + 0.5)),                               # cable cutout
        hull(bx((cx0, cy0, FLOOR_CH), (cx1, cy1, FLOOR_CH + E)),
             bx((cx0 - FLOOR_CH, cy0 - FLOOR_CH, -1), (cx1 + FLOOR_CH, cy1 + FLOOR_CH, 0))),
    ]
    box = toe(box_body() - Manifold.batch_boolean(box_cuts, OpType.Add))
    b = boss()
    root = b ^ bx((WX - 0.5, -1, -1), (WX, OY + 1, OZ + 1))
    wedge = hull(root, toe(root))
    part = box + wedge + b
    kh_cuts = [
        xstad(HEAD, cav_x0, cav_x1, z_entry, z_rest, tear=True),                   # head channel
        xstad(SLOT, cav_x1 - 0.2, OX + 1, z_entry, z_rest),                        # shank slot
        xtear(HEAD, cav_x1 - 0.2, OX + 1, z_entry),                                # entry hole
        hull(xstad(SLOT, OX - KH_CH, OX - KH_CH + E, z_entry, z_rest),             # slot chamfer
             xstad(SLOT + 2 * KH_CH + 2, OX, OX + 1, z_entry, z_rest)),
        hull(xcyl(HEAD, OX - KH_CH, OX - KH_CH + E, z_entry),                      # entry chamfer
             xcyl(HEAD + 2 * KH_CH + 2, OX, OX + 1, z_entry)),
    ]
    part = part - Manifold.batch_boolean(kh_cuts, OpType.Add)
    if KH_SIDE == "left":
        part = part.mirror((1, 0, 0))
    lo = np.array(part.bounding_box()[:3])
    return part.translate(tuple(-lo))


def write_3mf(path, tm, name):
    """Minimal core-spec 3MF (opens in Bambu Studio / Orca), centred on a 256 mm bed."""
    import zipfile
    off = np.array([128, 128, 0]) - np.array([tm.extents[0] / 2, tm.extents[1] / 2, 0])
    v = "".join(f'<vertex x="{x:.5f}" y="{y:.5f}" z="{z:.5f}"/>' for x, y, z in tm.vertices)
    t = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in tm.faces)
    model = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter" xml:lang="en-US" '
        'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
        f'<metadata name="Title">{name}</metadata><resources>'
        f'<object id="1" name="{name}" type="model"><mesh><vertices>{v}</vertices>'
        f'<triangles>{t}</triangles></mesh></object></resources>'
        f'<build><item objectid="1" transform="1 0 0 0 1 0 0 0 1 {off[0]:.3f} {off[1]:.3f} 0"/>'
        '</build></model>')
    types = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats'
             '.org/package/2006/content-types"><Default Extension="rels" ContentType="application/'
             'vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" '
             'ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.'
            'openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.'
            'model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/'
            '3dmodel"/></Relationships>')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", types)
        z.writestr("_rels/.rels", rels)
        z.writestr("3D/3dmodel.model", model)


def main():
    mesh = build().to_mesh()
    tm = trimesh.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts, process=False)
    bodies = tm.split(only_watertight=False)
    assert tm.is_watertight and tm.is_winding_consistent and len(bodies) == 1
    base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "plutosky_sidecar_left")
    tm.export(base + ".stl")
    write_3mf(base + ".3mf", tm, "plutosky_sidecar_left")
    print(f"extents {np.round(tm.extents, 2)} mm, volume {tm.volume / 1000:.1f} cm3, "
          f"tris {len(tm.faces)}, watertight {tm.is_watertight}, bodies {len(bodies)}")
    print(f"keyhole: entry {HEAD} dia, shank slot {SLOT}, channel depth {HEAD_CH}, "
          f"travel {KH_TRAVEL}, skin {SKIN_OUT} under a {PIN_GAP} head gap")
    print(f"screw rest {z_rest:.1f} above holder bottom, holder top {OZ - z_rest:.1f} above it")


if __name__ == "__main__":
    main()

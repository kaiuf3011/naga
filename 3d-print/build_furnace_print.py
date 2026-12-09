# Smart Furnace & Material Analysis System - 3D-print build (4 parts)
# Builds the line as 4 printable parts on solid bases with alignment pegs/sockets.
# Units: millimetres. Model scale: 30 mm per model unit (assembled line ~ 520 mm long).
import bpy, bmesh, math, os, struct, time
from mathutils import Matrix, Vector

OUT_DIR = globals().get('OUT_DIR', None)      # set before running to export STL files
U = 30.0                                       # mm per model unit
PI = math.pi
CLR = 0.25                                     # socket clearance per side (mm)
Y0 = 0.64                                      # top of base (model units)

def V(x, y, z):            # model coords (x, up, toward viewer) -> Blender (x, y, z-up) in mm
    return Vector((x * U, -z * U, y * U))

def rot(rx=0, ry=0, rz=0):  # single-axis model rotations -> Blender
    m = Matrix.Identity(4)
    if rx: m = m @ Matrix.Rotation(rx, 4, 'X')
    if ry: m = m @ Matrix.Rotation(ry, 4, 'Z')
    if rz: m = m @ Matrix.Rotation(-rz, 4, 'Y')
    return m

AX = {'y': Matrix.Identity(4), 'x': Matrix.Rotation(PI / 2, 4, 'Y'), 'z': Matrix.Rotation(PI / 2, 4, 'X')}

class Part:
    def __init__(self, name):
        self.name, self.bm = name, bmesh.new()
    def box(self, w, h, d, x, y, z, **r):
        if not r and abs((y - h / 2) - Y0) < 1e-6 and self.name != 'b': h += 0.05; y -= 0.025   # sink 1.5 mm into the base
        M = Matrix.Translation(V(x, y, z)) @ rot(**r) @ Matrix.Diagonal((w * U, d * U, h * U, 1))
        bmesh.ops.create_cube(self.bm, size=1.0, matrix=M)
    def cyl(self, rt, rb, h, x, y, z, axis='y', seg=40, **r):
        if axis == 'y' and not r and abs((y - h / 2) - Y0) < 1e-6: h += 0.05; y -= 0.025   # sink 1.5 mm into the base
        M = Matrix.Translation(V(x, y, z)) @ rot(**r) @ AX[axis]
        bmesh.ops.create_cone(self.bm, cap_ends=True, cap_tris=False, segments=seg,
                              radius1=rb * U, radius2=rt * U, depth=h * U, matrix=M)
    def sphere(self, r, x, y, z, sy=1.0, seg=32):
        M = Matrix.Translation(V(x, y, z)) @ Matrix.Diagonal((1, 1, sy, 1))
        bmesh.ops.create_uvsphere(self.bm, u_segments=seg, v_segments=seg // 2, radius=r * U, matrix=M)
    def torus(self, R, r, x, y, z, axis='y', seg=40, rs=12):
        M = Matrix.Translation(V(x, y, z)) @ AX[axis]
        bm, ring = self.bm, []
        for i in range(seg):
            a = 2 * PI * i / seg
            ring.append([bm.verts.new(M @ Vector(((R + r * math.cos(b)) * U * math.cos(a), (R + r * math.cos(b)) * U * math.sin(a), r * U * math.sin(b))))
                         for b in [2 * PI * j / rs for j in range(rs)]])
        for i in range(seg):
            for j in range(rs):
                bm.faces.new((ring[i][j], ring[(i + 1) % seg][j], ring[(i + 1) % seg][(j + 1) % rs], ring[i][(j + 1) % rs]))
    def tube(self, pts, r, n=10):
        P = [Vector(p) for p in pts]
        samp = []
        for i in range(len(P) - 1):               # Catmull-Rom sampling
            p0, p1, p2, p3 = P[max(i - 1, 0)], P[i], P[i + 1], P[min(i + 2, len(P) - 1)]
            for k in range(n):
                t = k / n
                samp.append(0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3))
        samp.append(P[-1])
        C = [V(*q) for q in samp]
        C = [c for i, c in enumerate(C) if i == 0 or (c - C[i - 1]).length > 1e-4]
        N, rs, bm = len(C), 14, self.bm
        T = [(C[min(i + 1, N - 1)] - C[max(i - 1, 0)]).normalized() for i in range(N)]
        nrm = T[0].orthogonal().normalized(); rings = []
        for i in range(N):
            nrm = (nrm - T[i] * nrm.dot(T[i])).normalized(); bi = T[i].cross(nrm)
            rings.append([bm.verts.new(C[i] + r * U * (math.cos(2 * PI * k / rs) * nrm + math.sin(2 * PI * k / rs) * bi)) for k in range(rs)])
        fs = []
        for i in range(N - 1):
            for k in range(rs):
                fs.append(bm.faces.new((rings[i][k], rings[i][(k + 1) % rs], rings[i + 1][(k + 1) % rs], rings[i + 1][k])))
        fs.append(bm.faces.new(list(reversed(rings[0])))); fs.append(bm.faces.new(rings[-1]))
        bmesh.ops.recalc_face_normals(bm, faces=fs)
    def prism(self, x0, x1, yz):                      # extrude a (y, z) polygon along model x
        bm = self.bm; a = [bm.verts.new(V(x0, y, z)) for y, z in yz]; b = [bm.verts.new(V(x1, y, z)) for y, z in yz]
        n = len(yz); fs = [bm.faces.new(a), bm.faces.new(list(reversed(b)))]
        for i in range(n): fs.append(bm.faces.new((a[i], b[i], b[(i + 1) % n], a[(i + 1) % n])))
        bmesh.ops.recalc_face_normals(bm, faces=fs)
    def frame_box(self, cx, cy, cz, w, h, d, t=0.05):
        for sy in (-1, 1):
            for sz in (-1, 1): self.box(w + t, t, t, cx, cy + sy * h / 2, cz + sz * d / 2)
        for sx in (-1, 1):
            for sz in (-1, 1): self.box(t, h, t, cx + sx * w / 2, cy, cz + sz * d / 2)
        for sx in (-1, 1):
            for sy in (-1, 1): self.box(t, t, d, cx + sx * w / 2, cy + sy * h / 2, cz)
    def base(self, x0, x1):
        self.x0, self.x1 = x0, x1
        self.box(x1 - x0 - 0.05, Y0, 3.1, (x0 + x1) / 2, Y0 / 2, -0.45)

# ---------- helpers on Blender objects ----------
def coll():
    c = bpy.data.collections.get('Smart Furnace Print')
    if not c:
        c = bpy.data.collections.new('Smart Furnace Print'); bpy.context.scene.collection.children.link(c)
    return c

def bm_obj(bm, name):
    me = bpy.data.meshes.new(name); bm.to_mesh(me); me.update()
    ob = bpy.data.objects.new(name, me); coll().objects.link(ob); return ob

def apply_mods(ob):
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    old = ob.data; ob.modifiers.clear(); ob.data = me; bpy.data.meshes.remove(old)

def boolean(ob, cutter_bm, op):
    cut = bm_obj(cutter_bm, ob.name + '_cut')
    m = ob.modifiers.new('B', 'BOOLEAN'); m.operation = op; m.solver = 'EXACT'; m.object = cut
    if op == 'UNION': m.use_self = True
    apply_mods(ob); me = cut.data; bpy.data.objects.remove(cut); bpy.data.meshes.remove(me)

def text_bm(txt, size, depth):
    cu = bpy.data.curves.new('t', 'FONT'); cu.body = txt; cu.size = size; cu.extrude = depth
    cu.align_x = 'CENTER'; cu.align_y = 'CENTER'
    ob = bpy.data.objects.new('t', cu); coll().objects.link(ob)
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    bm = bmesh.new(); bm.from_mesh(me)
    bpy.data.objects.remove(ob); bpy.data.curves.remove(cu); bpy.data.meshes.remove(me)
    return bm

def add_text(part, txt):
    tb = text_bm(txt, 14.0, 0.6)
    w = max(v.co.x for v in tb.verts) - min(v.co.x for v in tb.verts); lim = (part.x1 - part.x0) * U - 14
    if w > lim: bmesh.ops.scale(tb, vec=(lim / w, lim / w, 1), verts=tb.verts)
    M = Matrix.Translation(V((part.x0 + part.x1) / 2, Y0 / 2, 1.1) + Vector((0, -0.2, 0))) @ Matrix.Rotation(PI / 2, 4, 'X')
    bmesh.ops.transform(tb, matrix=M, verts=tb.verts)
    me = bpy.data.meshes.new('tt'); tb.to_mesh(me); part.bm.from_mesh(me); bpy.data.meshes.remove(me)

PEG, PEGL = 8.0, 8.0                                     # mm
PEG_Y = (-15.0, 40.0)                                    # Blender y of pegs (mm)
def pegs(part):                                          # male pegs on the right end
    for py in PEG_Y:
        x = part.x1 * U - 0.75 + PEGL / 2
        bmesh.ops.create_cube(part.bm, size=1, matrix=Matrix.Translation((x, py, PEG / 2)) @ Matrix.Diagonal((PEGL + 1.5, PEG, PEG, 1)))
def sockets_bm(part):                                    # female sockets on the left end
    bm = bmesh.new(); s = PEG + 2 * CLR
    for py in PEG_Y:
        x = part.x0 * U + 0.75 + (PEGL + 1.0) / 2 - 1.0
        bmesh.ops.create_cube(bm, size=1, matrix=Matrix.Translation((x, py, (PEG + 2 * CLR) / 2 - 1.0)) @ Matrix.Diagonal((PEGL + 3.0, s, s + 2.0, 1)))
    return bm

# ======================= PART 1: charging + standalone scale =======================
def part1():
    p = Part('Part1_Charging'); p.base(-7.3, -1.3)
    HX = [-6.4, -5.6, -4.8, -4.0]
    for x in (-6.85, -3.55):
        for z in (-0.36, 0.36): p.box(0.08, 3.2 - Y0, 0.08, x, (3.2 + Y0) / 2, z)
    for z in (-0.36, 0.36): p.box(3.5, 0.08, 0.06, -5.2, 3.18, z)
    for x in (-6.0, -5.2, -4.4):                          # mid posts: rails never span more than ~24 mm
        for z in (-0.36, 0.36): p.box(0.08, 3.2 - Y0, 0.08, x, (3.2 + Y0) / 2, z)
    holes = Part('holes'); p.cuts = [holes]
    for x in HX:
        p.box(0.51, 0.7, 0.51, x, 4.05, 0)                # square hopper body
        p.box(0.56, 0.05, 0.56, x, 4.4, 0)                # square rim lip
        p.box(0.53, 0.12, 0.53, x, 3.92, 0)               # colour band (raised)
        p.cyl(0.36, 0.09, 0.52, x, 3.45, 0, seg=4, ry=PI / 4)   # square funnel (overlaps plate)
        p.box(0.11, 0.66, 0.11, x, 2.92, 0)               # outlet chute, rests on the belt
        p.box(0.66, 0.05, 0.78, x, 3.235, 0)              # hopper plate (rests on both rails)
        p.box(0.12, 0.08, 0.04, x, 4.2, 0.27)             # RFID tag
        holes.box(0.41, 0.72, 0.41, x, 4.16, 0)           # feed hole: open top, 1.5 mm walls, 19 mm deep
    p.box(5.57, 0.06, 0.42, -4.115, 2.57, 0)             # conveyor belt (ends 0.9 mm before part 2's collar)
    for z in (-0.24, 0.24): p.box(5.57, 0.11, 0.05, -4.115, 2.585, z)   # rails sink into the cabinet top
    for x in (-6.75, -6.0, -5.2, -4.4, -3.6, -2.85, -2.1, -1.45):
        for z in (-0.22, 0.22): p.box(0.07, 2.54 - Y0, 0.07, x, (2.54 + Y0) / 2, z)
    p.cyl(0.05, 0.05, 0.46, -6.9, 2.57, 0, axis='z')
    # stand cover: sheet-metal cabinet around the legs; the conveyor now rests on its top
    cx, cw, ch = -4.175, 5.55, 2.55 - Y0
    p.box(cw, ch, 0.84, cx, (2.55 + Y0) / 2, 0)
    grooves = Part('grooves'); p.cuts.append(grooves)
    for z in (0.42, -0.42):
        for k in range(1, 5): grooves.box(0.03, ch - 0.16, 0.04, cx - cw / 2 + k * cw / 5, (2.55 + Y0) / 2, z)   # door seams
        for k in range(5):
            dx = cx - cw / 2 + (k + 0.5) * cw / 5
            for v in range(4): grooves.box(0.5, 0.03, 0.04, dx - 0.1, 2.25 - v * 0.08, z)                       # vent slots
            p.box(0.04, 0.16, 0.05, dx + 0.42, (2.55 + Y0) / 2 + 0.1, z)                                         # door handle
    return p

def part1_scale():                                       # standalone weighing scale - NOT connected to the line
    p = Part('Part1b_Standalone_Scale'); p.x0, p.x1 = -5.8, -4.6
    SX, SZ = -5.2, 2.55
    p.box(1.2, 0.04, 0.9, SX, 0.02, SZ)                  # foot plate for bed adhesion
    for sx in (-1, 1):
        for sz in (-1, 1): p.box(0.08, 0.88, 0.08, SX + sx * 0.5, 0.44, SZ + sz * 0.34)
    p.box(1.1, 0.05, 0.8, SX, 0.905, SZ); p.box(1.0, 0.04, 0.7, SX, 0.3, SZ)
    p.box(0.62, 0.1, 0.46, SX, 0.98, SZ); p.box(0.5, 0.04, 0.36, SX, 1.04, SZ)
    p.box(0.3, 0.13, 0.1, SX, 0.99, SZ + 0.23, rx=-0.3)
    p.cyl(0.11, 0.1, 0.07, SX, 1.085, SZ)                # weighing bowl
    return p

# ======================= PART 2: square furnace + gas, hinged lid =======================
HY, HZ, PIN_R = 2.88, -1.08, 0.034          # hinge axis (model units); pin hole ~2.0 mm for 1.75 mm filament

def part2():
    p = Part('Part2_Furnace'); p.base(-1.3, 1.6)
    p.box(2.3, 0.36, 2.2, 0, Y0 + 0.18, -0.05)          # square plinth (flush with base front)
    for sx in (-1, 1):
        for sz in (-1, 1): p.box(0.22, 0.12, 0.22, sx * 1.03, 1.06, sz * 1.03)   # PEEK corner supports
    # body: outer box, minus open-top cavity, front window and pin hole (boolean on its own)
    sh = Part('shell')
    sh.box(2.0, 1.8, 2.0, 0, 1.9, 0)
    for sx in (-1, 1):                                   # hinge ledges + body knuckles at the back
        sh.prism(sx * 0.67 - 0.28, sx * 0.67 + 0.28, [(2.84, -0.99), (2.84, -1.14), (2.66, -0.99)])   # 45-degree gusset, no overhang
        sh.cyl(0.08, 0.08, 0.56, sx * 0.67, HY, HZ, axis='x', seg=36)
    ob = bm_obj(sh.bm, 'shell')
    iu = Part('iu'); iu.box(0.1, 0.1, 0.1, 0, 1.2, 0); boolean(ob, iu.bm, 'UNION')   # fuse ledges + knuckles first
    for mk in (lambda c: c.box(1.7, 1.5, 1.7, 0, 2.2, 0),          # cavity: walls 4.5 mm, floor at y 1.45
               lambda c: c.box(0.9, 1.0, 0.5, 0, 2.0, 0.95),        # observation window through the front wall
               lambda c: c.cyl(PIN_R, PIN_R, 2.2, 0, HY, HZ, axis='x', seg=20)):
        cut = Part('c'); mk(cut); boolean(ob, cut.bm, 'DIFFERENCE')
    p.bm.from_mesh(ob.data); me = ob.data; bpy.data.objects.remove(ob); bpy.data.meshes.remove(me)
    # square rims
    for y in (1.06, 2.74):
        for sz in (-1, 1): p.box(2.08, 0.06, 0.06, 0, y, sz * 1.01)
        for sx in (-1, 1): p.box(0.06, 0.06, 2.08, sx * 1.01, y, 0)
    # crucible (graphite cup, gold melt surface inside) - visible when the lid is open
    cr = Part('cr'); cr.cyl(0.36, 0.33, 0.9, 0, 1.9, 0, seg=48)
    ob = bm_obj(cr.bm, 'cr'); c2 = Part('c2'); c2.cyl(0.29, 0.29, 0.4, 0, 2.3, 0, seg=40)
    boolean(ob, c2.bm, 'DIFFERENCE'); p.bm.from_mesh(ob.data); me = ob.data; bpy.data.objects.remove(ob); bpy.data.meshes.remove(me)
    # induction coil: helix around the crucible, held by 4 support strips
    pts = [(math.sin(t) * 0.48, 1.5 + 0.9 * t / (7 * 2 * PI), math.cos(t) * 0.48) for t in [k * 2 * PI / 16 for k in range(7 * 16 + 1)]]
    p.tube(pts, 0.032, n=2)
    for k in range(8):                                   # 8 support strips: coil never bridges more than ~11 mm
        a = PI / 8 + k * PI / 4; p.box(0.07, 1.0, 0.07, math.sin(a) * 0.48, 1.95, math.cos(a) * 0.48, ry=a)
    p.cyl(0.17, 0.17, 0.4, -1.1, 2.6, 0, axis='x')       # infeed collar (meets part 1 conveyor)
    p.box(0.1, 2.45 - Y0, 0.1, -1.2, (2.45 + Y0) / 2, 0)  # collar support post
    p.box(0.62, 0.08, 0.18, 1.27, 1.18, 0)               # launder (first half)
    p.box(0.08, 1.16 - Y0, 0.08, 1.45, (1.16 + Y0) / 2, 0) # launder support post
    for z in (-0.09, 0.09): p.box(0.62, 0.06, 0.03, 1.27, 1.24, z)
    p.box(0.5, 0.22, 0.06, 0, 0.84, 1.07)                # furnace display on plinth
    # gas: ports on the back wall (lid stays free to open)
    p.cyl(0.2, 0.2, 1.5, -0.85, Y0 + 0.75, -1.45); p.sphere(0.2, -0.85, Y0 + 1.5, -1.45)
    p.cyl(0.05, 0.05, 0.2, -0.85, 2.38, -1.45, seg=12); p.cyl(0.21, 0.21, 0.1, -0.85, 1.95, -1.45)
    p.tube([(-0.85, 2.42, -1.45), (-0.85, 2.62, -1.38), (-0.5, 2.5, -1.18), (-0.5, 2.45, -0.96)], 0.04)
    p.box(0.8, 0.12, 0.42, 1.05, Y0 + 0.06, -1.45); p.cyl(0.16, 0.16, 0.56, 0.85, 0.9, -1.45, axis='x')
    p.box(0.3, 0.36, 0.34, 1.25, 0.94, -1.45)
    p.tube([(1.25, 1.1, -1.45), (1.25, 2.1, -1.4), (0.55, 2.35, -1.18), (0.5, 2.35, -0.96)], 0.045)
    p.box(0.06, 2.55 - Y0, 0.06, -0.675, (2.55 + Y0) / 2, -1.28)   # pipe supports
    p.box(0.06, 2.2 - Y0, 0.06, 0.9, (2.2 + Y0) / 2, -1.29)
    for x, y in ((-0.5, 2.45), (0.5, 2.35)): p.cyl(0.07, 0.07, 0.1, x, y, -1.03, axis='z', seg=20)
    p.cyl(0.04, 0.04, 0.16, 0, 2.2, -1.06, axis='z', seg=14)   # oxygen sensor
    return p

def part2_lid():
    l = Part('Part2b_Furnace_Lid')
    l.box(2.06, 0.16, 2.0, 0, 2.88, 0.04)                # plate 2.80-2.96, back edge 1.2 mm clear of body knuckles
    l.cyl(0.08, 0.08, 0.74, 0, HY, HZ, axis='x', seg=36) # lid knuckle (0.6 mm gap to body knuckles)
    l.box(0.74, 0.16, 0.14, 0, 2.88, -1.01)              # knuckle web
    l.box(1.2, 0.06, 1.2, 0, 2.99, 0.04)                 # raised boss
    l.cyl(0.12, 0.12, 0.2, 0, 3.1, 0.04); l.cyl(0.16, 0.16, 0.05, 0, 3.22, 0.04)   # top port
    for i in range(16):                                  # bolt heads around the edge
        t = i / 16 * 4
        side, f = int(t), t - int(t)
        x, z = [(-0.9 + 1.8 * f, 0.92), (0.9, 0.92 - 1.84 * f), (0.9 - 1.8 * f, -0.92), (-0.9, -0.92 + 1.84 * f)][side]
        l.cyl(0.035, 0.035, 0.06, x, 2.985, z + 0.04, seg=10)
    for x in (-0.24, 0.24): l.box(0.06, 0.12, 0.06, x, 3.02, 0.9)   # handle posts
    l.box(0.56, 0.05, 0.08, 0, 3.09, 0.9)                # handle bar
    return l

# ======================= PART 3: moulds + cooling =======================
def part3():
    p = Part('Part3_Casting_Cooling'); p.base(1.6, 5.0)
    p.box(3.35, 0.14, 0.5, 3.32, 0.70, 0)
    for z in (-0.27, 0.27): p.box(3.35, 0.18, 0.05, 3.32, 0.71, z)
    p.box(0.68, 0.08, 0.18, 1.96, 1.18, 0)               # launder second half (1.2 mm gap to part 2)
    for z in (-0.09, 0.09): p.box(0.68, 0.06, 0.03, 1.96, 1.24, z)
    p.box(0.08, 1.14 - Y0, 0.08, 1.8, (1.14 + Y0) / 2, 0)  # launder support post
    p.box(0.95, 0.91 - Y0, 0.85, 2.25, (0.91 + Y0) / 2, 0)   # mould tray, solid to the base
    p.box(0.36, 0.1, 0.17, 2.25, 0.95, 0)                # cast bar
    p.cyl(0.03, 0.03, 0.18, 2.25, 1.07, 0, seg=14)       # pour stream: supports the launder end
    p.cyl(0.1, 0.1, 0.05, 2.25, 0.93, 0.3)               # coin
    p.torus(0.085, 0.028, 2.25, 0.93, -0.3)              # ring
    # cooling chamber (open frame + roof so fans have support)
    p.frame_box(3.55, 1.14, 0, 1.17, 1.02, 1.12)
    p.box(1.21, 0.05, 1.16, 3.55, 1.66, 0)
    for x in (3.3, 3.8): p.cyl(0.235, 0.235, 0.08, x, 1.72, 0); p.cyl(0.05, 0.05, 0.05, x, 1.78, 0, seg=16)
    p.box(0.8, 0.8, 0.5, 2.6, Y0 + 0.4, -1.4)            # purification & recirculation tank
    for x in (3.15, 3.35): p.cyl(0.08, 0.08, 0.6, x, Y0 + 0.3, -1.4, seg=20)
    p.tube([(2.95, 1.2, -1.4), (3.3, 1.53, -1.13), (3.55, 1.51, -0.58)], 0.041)
    p.box(0.06, 1.5 - Y0, 0.06, 3.3, (1.5 + Y0) / 2, -1.13)  # pipe support
    # polishing chamber: closed box, recessed viewing window with buffing wheel, conveyor slots
    bx = Part('polbox'); bx.box(0.66, 1.0, 1.0, 4.62, 1.14, 0)
    ob = bm_obj(bx.bm, 'polbox')
    for mk in (lambda c: c.box(0.34, 0.58, 0.24, 4.62, 1.11, 0.5),          # window recess, 3.6 mm deep
               lambda c: c.box(0.08, 0.17, 0.6, 4.29, 0.865, 0),            # conveyor slot in
               lambda c: c.box(0.08, 0.17, 0.6, 4.95, 0.865, 0)):           # conveyor slot out
        cut = Part('c'); mk(cut); boolean(ob, cut.bm, 'DIFFERENCE')
    p.bm.from_mesh(ob.data); me = ob.data; bpy.data.objects.remove(ob); bpy.data.meshes.remove(me)
    p.box(0.7, 0.05, 1.04, 4.62, 1.665, 0)                              # roof
    p.cyl(0.14, 0.14, 0.1, 4.62, 1.09, 0.41, axis='z', seg=40)          # buffing wheel in the window
    p.cyl(0.04, 0.04, 0.14, 4.62, 1.09, 0.43, axis='z', seg=16)          # wheel hub
    p.box(0.3, 0.08, 0.1, 4.62, 0.85, 0.41)                             # bar under the wheel
    p.box(0.2, 0.08, 0.03, 4.62, 1.55, 0.51)                             # name plate
    p.cyl(0.035, 0.035, 0.04, 4.86, 1.55, 0.51, axis='z', seg=14)        # status light
    p.tube([(4.62, 1.66, 0.0), (4.62, 1.95, -0.2), (4.62, 1.9, -0.62), (4.62, 1.25, -0.76), (4.62, 0.66, -0.76)], 0.05)  # dust extraction to base
    return p

# ======================= PART 4: analysis, laser, output, HMI =======================
def part4():
    p = Part('Part4_Analysis_Laser_Output'); p.base(5.0, 10.0)
    p.box(3.5, 0.14, 0.5, 6.8, 0.70, 0)
    for z in (-0.27, 0.27): p.box(3.5, 0.18, 0.05, 6.8, 0.71, z)
    for z in (-0.62, 0.62): p.box(0.08, 1.0, 0.08, 5.8, Y0 + 0.5, z)
    p.box(0.12, 0.08, 1.32, 5.8, 1.64, 0)                # gantry
    p.cyl(0.12, 0.06, 0.28, 5.8, 1.475, 0)                # XRF head (tapers down: self-supporting)
    p.cyl(0.03, 0.03, 0.46, 5.8, 1.1, 0, seg=14)         # X-ray beam column to the bar
    for z in (0.4, -0.4):                                # thermal / vision cameras sit on top of the gantry
        p.box(0.16, 0.14, 0.2, 5.8, 1.75, z); p.cyl(0.04, 0.04, 0.06, 5.8, 1.75, z + 0.12, axis='z', seg=16)
    p.box(0.36, 0.12, 0.17, 5.8, 0.83, 0)                # bar under analysis
    # laser enclosure: frame, back wall, roof (front open to show the head)
    p.frame_box(7.6, 1.19, 0, 1.1, 1.1, 1.0)
    p.box(1.1, 1.1, 0.04, 7.6, 1.19, -0.5); p.box(1.14, 0.05, 1.04, 7.6, 1.76, 0)
    p.box(1.14, 0.08, 0.08, 7.6, 1.7, 0)                 # laser rail (bridges between frame sides)
    p.cyl(0.11, 0.04, 0.26, 7.6, 1.55, 0, seg=24)       # laser head (tapers down: self-supporting)
    p.cyl(0.035, 0.035, 0.08, 7.6, 1.37, 0, seg=16)      # nozzle
    p.cyl(0.025, 0.025, 0.46, 7.6, 1.11, 0, seg=12)      # laser beam column to the bar
    p.box(0.36, 0.12, 0.17, 7.6, 0.83, 0)                # bar being engraved
    p.box(0.22, 0.3, 0.06, 8.28, 1.3, 0.48); p.box(0.08, 0.6, 0.06, 8.28, 0.93, 0.48)  # engraving control
    # output drawer + bar + certificate plaque
    p.box(0.8, 0.26, 0.9, 9.3, Y0 + 0.13, 0); p.box(0.36, 0.12, 0.17, 9.3, 0.96, 0)
    p.box(0.5, 0.66, 0.06, 9.55, 1.22, -0.3, rx=-0.15)  # certificate plaque standing on the drawer
    # HMI cabinet
    p.box(1.1, 2.2, 0.6, 6.7, Y0 + 1.1, -1.45)
    p.box(0.98, 0.64, 0.04, 6.7, 2.25, -1.14)            # screen bezel (raised)
    for x in (6.35, 6.5, 6.65, 6.8): p.cyl(0.04, 0.04, 0.05, x, 1.78, -1.13, axis='z', seg=16)
    p.cyl(0.07, 0.07, 0.06, 7.0, 1.78, -1.12, axis='z', seg=20)   # e-stop
    p.cyl(0.025, 0.025, 0.12, 7.1, 2.9, -1.45, seg=10)
    for y in (2.98, 3.1, 3.22): p.cyl(0.055, 0.055, 0.12, 7.1, y, -1.45, seg=20)   # stack light
    p.box(0.9, 0.7, 0.5, 9.3, Y0 + 0.35, -1.45)          # power supply / inverters
    for x in (9.1, 9.5): p.cyl(0.1, 0.1, 0.04, x, 1.0, -1.19, axis='z', seg=24)
    return p

# ======================= build =======================
def clean(ob):                                           # drop zero-volume slivers left by the boolean
    bm = bmesh.new(); bm.from_mesh(ob.data)
    bmesh.ops.dissolve_degenerate(bm, dist=1e-4, edges=bm.edges[:])
    seen, kill = set(), []
    for f in bm.faces:
        if f in seen: continue
        isl, stack = [], [f]; seen.add(f)
        while stack:
            g = stack.pop(); isl.append(g)
            for e in g.edges:
                for h in e.link_faces:
                    if h not in seen: seen.add(h); stack.append(h)
        cs = [v.co for g in isl for v in g.verts]
        ext = max(max(c[k] for c in cs) - min(c[k] for c in cs) for k in range(3))
        if len(isl) < 8 or ext < 0.5: kill += isl
    bmesh.ops.delete(bm, geom=kill, context='FACES')
    bm.to_mesh(ob.data); bm.free()

def write_stl(ob, path, dx=0.0, dz=0.0, dy=0.0):
    me = ob.data; me.calc_loop_triangles()
    with open(path, 'wb') as f:
        f.write(b'Smart Furnace print'.ljust(80, b' ')); f.write(struct.pack('<I', len(me.loop_triangles)))
        for t in me.loop_triangles:
            f.write(struct.pack('<3f', *t.normal))
            for vi in t.vertices:
                co = me.vertices[vi].co; f.write(struct.pack('<3f', co.x + dx, co.y + dy, co.z + dz))
            f.write(b'\0\0')

def build():
    c = coll()
    for ob in list(c.objects):
        me = ob.data; bpy.data.objects.remove(ob)
        if me and me.users == 0 and isinstance(me, bpy.types.Mesh): bpy.data.meshes.remove(me)
    report = []
    parts = [part1(), part2(), part3(), part4()]
    labels = ['1', '2', '3', '4']                        # big raised part numbers (strokes > 1.5 mm)
    for i, p in enumerate(parts):
        t = time.time()
        if i < 3: pegs(p)
        add_text(p, labels[i])
        ob = bm_obj(p.bm, p.name)
        inner = Part('i'); inner.box(0.1, 0.1, 0.1, (p.x0 + p.x1) / 2, 0.2, -0.45)
        boolean(ob, inner.bm, 'UNION')                  # resolves all overlaps into one watertight solid
        if i > 0: boolean(ob, sockets_bm(p), 'DIFFERENCE')
        for cu in getattr(p, 'cuts', []): boolean(ob, cu.bm, 'DIFFERENCE')
        clean(ob)
        dims = [round(v, 1) for v in ob.dimensions]
        bm = bmesh.new(); bm.from_mesh(ob.data)
        nonman = sum(1 for e in bm.edges if not e.is_manifold); bm.free()
        report.append({'part': p.name, 'size_mm': dims, 'tris': len(ob.data.polygons), 'non_manifold_edges': nonman, 'sec': round(time.time() - t, 1)})
        if OUT_DIR:
            os.makedirs(OUT_DIR, exist_ok=True)
            write_stl(ob, os.path.join(OUT_DIR, p.name + '.stl'), -(p.x0 + p.x1) / 2 * U)
    sc = part1_scale(); scob = bm_obj(sc.bm, sc.name)
    inner = Part('i'); inner.box(0.1, 0.1, 0.1, -5.2, 0.6, 2.55); boolean(scob, inner.bm, 'UNION'); clean(scob)
    report.append({'part': sc.name, 'size_mm': [round(v, 1) for v in scob.dimensions], 'tris': len(scob.data.polygons)})
    if OUT_DIR: write_stl(scob, os.path.join(OUT_DIR, sc.name + '.stl'), 5.2 * U, 0.0, 2.55 * U)
    # hinged lid: its own print, origin on the hinge axis so it can be opened in Blender (rotate X)
    l = part2_lid(); lob = bm_obj(l.bm, l.name)
    hole = Part('h'); hole.cyl(PIN_R, PIN_R, 1.0, 0, HY, HZ, axis='x', seg=20)
    inner = Part('i'); inner.box(0.1, 0.06, 0.1, 0, 2.88, 0.3)
    boolean(lob, inner.bm, 'UNION'); boolean(lob, hole.bm, 'DIFFERENCE'); clean(lob)
    bm = bmesh.new(); bm.from_mesh(lob.data); nonman = sum(1 for e in bm.edges if not e.is_manifold); bm.free()
    report.append({'part': l.name, 'size_mm': [round(v, 1) for v in lob.dimensions], 'tris': len(lob.data.polygons), 'non_manifold_edges': nonman})
    if OUT_DIR: write_stl(lob, os.path.join(OUT_DIR, l.name + '.stl'), 0.0, -2.8 * U)
    piv = V(0, HY, HZ); lob.data.transform(Matrix.Translation(-piv)); lob.location = piv
    lob.location.x += 12.0
    # lay the parts out side by side (assembled order) with a small gap so they read as 4 parts
    for i, ob in enumerate([c.objects[p.name] for p in parts]):
        ob.location.x = i * 12.0
    return report

result = {'parts': build()}
print(result)

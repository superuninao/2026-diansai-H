"""Photorealistic parametric Blender 4.0 remodel & studio renderer for the
2026 NUEDC Problem H competition robot (V2 — Lighting, Framing, UV & Detail Refined).

Grounded 1:1 in the real vehicle photos, WHEELTEC 2026 3-wheel chassis &
four-bar linkage stroke drawings (31 / 35 / 55.5 / 13 mm), and cad/build_26h_vehicle_cad.py.

Run with:
    blender -b --python cad/blender/build_26h_blender.py -- --mode preview
    blender -b --python cad/blender/build_26h_blender.py -- --mode final
"""

import math
import os
import sys
import bpy
import bmesh
from mathutils import Vector

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
TEX_DIR = os.path.join(SCRIPT_DIR, "textures")
RENDER_DIR = os.path.join(SCRIPT_DIR, "renders")
os.makedirs(RENDER_DIR, exist_ok=True)

MM = 0.001

argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
MODE = "preview"
if "--mode" in argv:
    idx = argv.index("--mode")
    if idx + 1 < len(argv):
        MODE = argv[idx + 1]

# ============================================================================
# 1. Exact Engineering Dimensions (mm) - Matched to Real Photos & Stroke Spec
# ============================================================================
CHASSIS_L = 320.0
CHASSIS_W = 240.0
DECK_T = 3.2
WHEEL_D = 65.0
WHEEL_R = WHEEL_D / 2.0        # 32.5 mm
WHEEL_W = 27.0
WHEEL_X = -102.0
WHEEL_Y = 104.5
DECK_Z0 = 38.0
DECK_Z1 = DECK_Z0 + DECK_T     # 41.2 mm

CASTER_X = 128.0
CASTER_WHEEL_D = 28.0
CASTER_WHEEL_R = CASTER_WHEEL_D / 2.0

# Exact WHEELTEC Four-Bar Linkage + ZhangDaTou X42S V2.0B
H_MOTOR_AXIS = 31.0
L1_CRANK = 35.0
L2_ROD = 55.5
H_CAP_OFFSET = 13.0
BEAM_LENGTH = 250.0

X_PIVOT = -138.0
X_CAP_PIN = X_PIVOT + BEAM_LENGTH  # +112.0 mm
X_MOTOR = 94.0
Z_MOTOR = DECK_Z1 + H_MOTOR_AXIS   # 72.2 mm

CRANK_NEUTRAL_DEG = -28.0
_phi0 = math.radians(CRANK_NEUTRAL_DEG)
X_CRANK_PIN = X_MOTOR + L1_CRANK * math.cos(_phi0)
Z_CRANK_PIN = Z_MOTOR + L1_CRANK * math.sin(_phi0)
_dx_rod = X_CAP_PIN - X_CRANK_PIN
assert abs(_dx_rod) < L2_ROD, "Four-bar linkage cannot close!"
_dz_rod = math.sqrt(L2_ROD * L2_ROD - _dx_rod * _dx_rod)
Z_CAP_PIN = Z_CRANK_PIN + _dz_rod
ROD_ANGLE_RAD = math.atan2(_dz_rod, _dx_rod)

PIPE_OD = 20.0
PIPE_OR = PIPE_OD / 2.0
PIPE_ID = 14.4
PIPE_IR = PIPE_ID / 2.0
Z_PIPE_CENTER = Z_CAP_PIN + H_CAP_OFFSET
BALL_R = 5.0
BALL_X = (X_PIVOT + X_CAP_PIN) / 2.0  # -13.0 mm (0 cm mark)
BALL_Z = Z_PIPE_CENTER - PIPE_IR + BALL_R

MOTOR_BODY = 42.3
MOTOR_FRONT_Y = 2.0
BRACKET_T = 3.5
COUPLER_LEN = 18.0
LINK_T = 5.0
CRANK_Y0 = 23.5
ROD_Y0 = 28.7

# Overhead dual-K230 gantry (centered above 0 cm beam midpoint)
GANTRY_X = -10.0
MAST_LEFT_Y = 102.0
MAST_RIGHT_Y = -94.0
GANTRY_Z = 248.0


# ============================================================================
# 2. Scene & Material Helpers
# ============================================================================
def reset_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0


def new_collection(name, parent=None):
    col = bpy.data.collections.new(name)
    if parent is None:
        bpy.context.scene.collection.children.link(col)
    else:
        parent.children.link(col)
    return col


def link_obj(obj, col):
    for c in list(obj.users_collection):
        c.objects.unlink(obj)
    col.objects.link(obj)
    return obj


def set_smooth(obj, smooth=True):
    if obj.type != "MESH":
        return
    for p in obj.data.polygons:
        p.use_smooth = smooth


def add_bevel(obj, width_mm=0.4, segments=2):
    mod = obj.modifiers.new("Bevel", "BEVEL")
    mod.width = width_mm * MM
    mod.segments = segments
    mod.limit_method = "ANGLE"
    mod.angle_limit = math.radians(32.0)
    return mod


def assign_mat(obj, mat):
    if obj.data.materials:
        obj.data.materials[0] = mat
    else:
        obj.data.materials.append(mat)


def make_pbr_mat(
    name,
    color,
    metallic=0.0,
    roughness=0.4,
    coat=0.0,
    coat_roughness=0.1,
    transmission=0.0,
    ior=1.45,
    emission_color=None,
    emission_strength=0.0,
    noise_scale=0.0,
    bump_strength=0.0,
):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    bsdf.inputs["IOR"].default_value = ior
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = coat
        bsdf.inputs["Coat Roughness"].default_value = coat_roughness
    if "Transmission Weight" in bsdf.inputs and transmission > 0.0:
        bsdf.inputs["Transmission Weight"].default_value = transmission
    if emission_color is not None and emission_strength > 0.0:
        bsdf.inputs["Emission Color"].default_value = (*emission_color, 1.0)
        bsdf.inputs["Emission Strength"].default_value = emission_strength

    if noise_scale > 0.0 and bump_strength > 0.0:
        tex_coord = nt.nodes.new("ShaderNodeTexCoord")
        noise = nt.nodes.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = noise_scale
        noise.inputs["Detail"].default_value = 6.0
        bump = nt.nodes.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = bump_strength
        bump.inputs["Distance"].default_value = 0.0005
        nt.links.new(tex_coord.outputs["Object"], noise.inputs["Vector"])
        nt.links.new(noise.outputs["Fac"], bump.inputs["Height"])
        nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return mat


def make_image_mat(
    name,
    image_filename,
    roughness=0.25,
    metallic=0.0,
    coat=0.2,
    emission_strength=0.0,
):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = coat
        bsdf.inputs["Coat Roughness"].default_value = 0.08

    tex = nt.nodes.new("ShaderNodeTexImage")
    img_path = os.path.join(TEX_DIR, image_filename)
    img = bpy.data.images.load(img_path, check_existing=True)
    tex.image = img
    tex.extension = "CLIP"

    nt.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
    if emission_strength > 0.0:
        nt.links.new(tex.outputs["Color"], bsdf.inputs["Emission Color"])
        bsdf.inputs["Emission Strength"].default_value = emission_strength

    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return mat


def make_tire_mat():
    mat = bpy.data.materials.new("Rubber_Tire_Tread")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Base Color"].default_value = (0.018, 0.020, 0.023, 1.0)
    bsdf.inputs["Roughness"].default_value = 0.72

    tex = nt.nodes.new("ShaderNodeTexImage")
    img = bpy.data.images.load(os.path.join(TEX_DIR, "tire_tread_bump.png"), check_existing=True)
    img.colorspace_settings.name = "Non-Color"
    tex.image = img

    bump = nt.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.75
    bump.inputs["Distance"].default_value = 0.0020

    nt.links.new(tex.outputs["Color"], bump.inputs["Height"])
    nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return mat


def build_materials():
    m = {}
    # Deep rich matte-satin black chassis (matching WHEELTEC amvpr2.jpg!)
    m["chassis"] = make_pbr_mat("Chassis_Black", (0.016, 0.018, 0.022), roughness=0.34, coat=0.22, coat_roughness=0.18, noise_scale=320.0, bump_strength=0.05)
    m["acrylic_gloss"] = make_pbr_mat("Acrylic_Black_Gloss", (0.009, 0.010, 0.013), roughness=0.10, coat=0.72, coat_roughness=0.06)
    m["motor_body"] = make_pbr_mat("Stepper_Body_Black", (0.022, 0.024, 0.028), metallic=0.25, roughness=0.40, noise_scale=380.0, bump_strength=0.05)
    m["bracket_black"] = make_pbr_mat("Bracket_Anodized_Black", (0.020, 0.022, 0.026), metallic=0.68, roughness=0.32)
    m["aluminum_sand"] = make_pbr_mat("Aluminum_Sandblasted", (0.72, 0.74, 0.78), metallic=0.92, roughness=0.28, noise_scale=520.0, bump_strength=0.03)
    m["stainless"] = make_pbr_mat("Stainless_Steel", (0.80, 0.82, 0.86), metallic=0.96, roughness=0.15)
    m["chrome_ball"] = make_pbr_mat("Chrome_Steel_Ball", (0.94, 0.96, 0.99), metallic=1.0, roughness=0.035)
    m["brass"] = make_pbr_mat("Brass_Standoff", (0.78, 0.56, 0.16), metallic=0.92, roughness=0.24)
    m["rubber"] = make_tire_mat()
    m["rubber_plain"] = make_pbr_mat("Rubber_Plain", (0.020, 0.022, 0.025), roughness=0.74)
    m["wheel_rim"] = make_pbr_mat("Wheel_Rim_Dark", (0.038, 0.042, 0.048), metallic=0.22, roughness=0.30)
    m["white_3dp"] = make_pbr_mat("White_PLA_3DP", (0.78, 0.79, 0.77), roughness=0.48, noise_scale=440.0, bump_strength=0.04)
    m["ppr_white"] = make_pbr_mat("PPR_Pipe_White", (0.84, 0.86, 0.85), roughness=0.26, coat=0.25, coat_roughness=0.16)
    m["green_trough"] = make_pbr_mat("Green_Trough_Paint", (0.025, 0.44, 0.11), roughness=0.26, coat=0.35, coat_roughness=0.14)
    m["pcb_blue"] = make_image_mat("PCB_Carrier_Blue", "carrier_pcb_blue.png", roughness=0.28, coat=0.35)
    m["pcb_blue_plain"] = make_pbr_mat("PCB_Blue_Plain", (0.025, 0.15, 0.42), roughness=0.28, coat=0.35)
    m["pcb_red"] = make_pbr_mat("PCB_Red_Driver", (0.52, 0.035, 0.035), roughness=0.28, coat=0.35)
    m["mspm0_top"] = make_image_mat("MSPM0_Top", "mspm0_tianmengxing.png", roughness=0.26, coat=0.25)
    m["pcb_white"] = make_pbr_mat("PCB_White_Plain", (0.82, 0.84, 0.86), roughness=0.28)
    m["oled_screen"] = make_image_mat("OLED_096_Screen", "oled_096.png", roughness=0.20, coat=0.12, emission_strength=2.4)
    m["x42s_oled"] = make_image_mat("X42S_OLED_Screen", "x42s_oled.png", roughness=0.18, coat=0.15, emission_strength=2.0)
    m["k230_main"] = make_image_mat("K230_Main_LCD", "k230_screen_main.png", roughness=0.22, coat=0.10, emission_strength=1.45)
    m["k230_fpv"] = make_image_mat("K230_FPV_LCD", "k230_screen_fpv.png", roughness=0.22, coat=0.10, emission_strength=1.45)
    m["ruler"] = make_image_mat("Ruler_Paper", "ruler_cm.png", roughness=0.60, coat=0.0)
    m["battery_blue"] = make_pbr_mat("Battery_Shrink_Blue", (0.025, 0.22, 0.66), roughness=0.22, coat=0.55, coat_roughness=0.12)
    m["battery_label"] = make_image_mat("Battery_Label", "battery_label.png", roughness=0.36, coat=0.12)
    m["xt60_yellow"] = make_pbr_mat("XT60_Yellow", (0.90, 0.60, 0.02), roughness=0.32)
    m["jst_white"] = make_pbr_mat("JST_White", (0.84, 0.84, 0.82), roughness=0.38)
    m["ic_black"] = make_pbr_mat("IC_Package_Black", (0.022, 0.024, 0.028), roughness=0.42)
    m["lens_glass"] = make_pbr_mat("Lens_Coated_Glass", (0.03, 0.07, 0.16), metallic=0.12, roughness=0.02, coat=1.0, coat_roughness=0.02)
    m["clear_acrylic"] = make_pbr_mat("Clear_Acrylic_Case", (0.90, 0.95, 1.0), roughness=0.04, transmission=0.88, ior=1.49, coat=0.65)
    m["qc_pass"] = make_image_mat("QC_Pass_Sticker", "qc_pass_sticker.png", roughness=0.30, coat=0.2)
    m["ribbon_white"] = make_pbr_mat("Ribbon_White", (0.78, 0.83, 0.90), roughness=0.42)
    m["wire_red"] = make_pbr_mat("Wire_Red", (0.72, 0.04, 0.035), roughness=0.36)
    m["wire_black"] = make_pbr_mat("Wire_Black", (0.022, 0.024, 0.028), roughness=0.40)
    m["wire_yellow"] = make_pbr_mat("Wire_Yellow", (0.88, 0.68, 0.02), roughness=0.36)
    m["wire_orange"] = make_pbr_mat("Wire_Orange", (0.88, 0.30, 0.02), roughness=0.36)
    m["wire_green"] = make_pbr_mat("Wire_Green", (0.04, 0.46, 0.10), roughness=0.36)
    m["wire_blue"] = make_pbr_mat("Wire_Blue", (0.04, 0.18, 0.72), roughness=0.36)
    m["wire_brown"] = make_pbr_mat("Wire_Brown", (0.28, 0.15, 0.06), roughness=0.40)
    m["led_blue"] = make_pbr_mat("LED_Blue_Glow", (0.05, 0.45, 1.0), roughness=0.2, emission_color=(0.08, 0.52, 1.0), emission_strength=9.0)
    m["screen_tab_green"] = make_pbr_mat("Screen_Tab_Green", (0.08, 0.58, 0.32), roughness=0.28)
    return m


# ============================================================================
# 3. Geometry Primitives (mm -> meters)
# ============================================================================
def create_box(name, size_mm, center_mm, mat, col, rot_deg=(0, 0, 0), bevel_mm=0.3):
    sx, sy, sz = [v * MM for v in size_mm]
    mesh = bpy.data.meshes.new(name)
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=(sx, sy, sz), verts=bm.verts)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    obj.location = [v * MM for v in center_mm]
    obj.rotation_euler = [math.radians(a) for a in rot_deg]
    link_obj(obj, col)
    assign_mat(obj, mat)
    if bevel_mm > 0:
        add_bevel(obj, bevel_mm, segments=2)
    return obj


def create_textured_quad_box(name, size_mm, center_mm, top_mat, side_mat, col, rot_deg=(0, 0, 0), top_face_axis="+Z"):
    """Create a box where one specified face has correctly oriented (non-mirrored) 0..1 UVs."""
    sx, sy, sz = [v * MM for v in size_mm]
    mesh = bpy.data.meshes.new(name)
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=(sx, sy, sz), verts=bm.verts)
    uv_layer = bm.loops.layers.uv.new("UVMap")

    target_normal = {
        "+Z": Vector((0, 0, 1)),
        "-Z": Vector((0, 0, -1)),
        "+Y": Vector((0, 1, 0)),
        "-Y": Vector((0, -1, 0)),
        "+X": Vector((1, 0, 0)),
        "-X": Vector((-1, 0, 0)),
    }[top_face_axis]

    for f in bm.faces:
        if f.normal.dot(target_normal) > 0.9:
            f.material_index = 0
            for loop in f.loops:
                co = loop.vert.co
                if top_face_axis == "+Z":
                    u = (co.x / sx) + 0.5
                    v = (co.y / sy) + 0.5
                elif top_face_axis == "-Z":
                    u = 0.5 - (co.x / sx)
                    v = (co.y / sy) + 0.5
                elif top_face_axis == "+Y":
                    # Looking from +Y toward -Y: left is +X, right is -X -> invert X so text reads left-to-right!
                    u = 0.5 - (co.x / sx)
                    v = (co.z / sz) + 0.5
                elif top_face_axis == "-Y":
                    u = (co.x / sx) + 0.5
                    v = (co.z / sz) + 0.5
                elif top_face_axis == "+X":
                    u = (co.y / sy) + 0.5
                    v = (co.z / sz) + 0.5
                else:
                    u = 0.5 - (co.y / sy)
                    v = (co.z / sz) + 0.5
                loop[uv_layer].uv = (u, v)
        else:
            f.material_index = 1
            for loop in f.loops:
                loop[uv_layer].uv = (0.0, 0.0)

    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    obj.location = [v * MM for v in center_mm]
    obj.rotation_euler = [math.radians(a) for a in rot_deg]
    link_obj(obj, col)
    obj.data.materials.append(top_mat)
    obj.data.materials.append(side_mat)
    return obj


def create_cylinder(name, radius_mm, height_mm, center_mm, mat, col, rot_deg=(0, 0, 0), segs=36, bevel_mm=0.2):
    mesh = bpy.data.meshes.new(name)
    bm = bmesh.new()
    bmesh.ops.create_cone(
        bm, cap_ends=True, cap_tris=False, segments=segs,
        radius1=radius_mm * MM, radius2=radius_mm * MM, depth=height_mm * MM,
    )
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    obj.location = [v * MM for v in center_mm]
    obj.rotation_euler = [math.radians(a) for a in rot_deg]
    link_obj(obj, col)
    assign_mat(obj, mat)
    set_smooth(obj, True)
    if bevel_mm > 0:
        add_bevel(obj, bevel_mm, segments=2)
    return obj


def create_screw(name, pos_mm, axis_rot_deg, head_r_mm, head_h_mm, mat, col):
    return create_cylinder(name, head_r_mm, head_h_mm, pos_mm, mat, col, rot_deg=axis_rot_deg, segs=20, bevel_mm=0.35)


def create_wire(name, points_mm, radius_mm, mat, col):
    curve = bpy.data.curves.new(name, type="CURVE")
    curve.dimensions = "3D"
    curve.bevel_depth = radius_mm * MM
    curve.bevel_resolution = 5
    curve.resolution_u = 18
    ns = curve.splines.new("NURBS")
    ns.points.add(len(points_mm) - 1)
    for i, pt in enumerate(points_mm):
        ns.points[i].co = (pt[0] * MM, pt[1] * MM, pt[2] * MM, 1.0)
    ns.use_endpoint_u = True
    ns.order_u = min(4, len(points_mm))
    obj = bpy.data.objects.new(name, curve)
    link_obj(obj, col)
    assign_mat(obj, mat)
    return obj


def create_flat_ribbon(name, points_mm, width_mm, thick_mm, mat, col):
    curve = bpy.data.curves.new(name, type="CURVE")
    curve.dimensions = "3D"
    curve.extrude = (width_mm * 0.5) * MM
    curve.bevel_depth = (thick_mm * 0.5) * MM
    curve.bevel_resolution = 2
    curve.resolution_u = 20
    ns = curve.splines.new("NURBS")
    ns.points.add(len(points_mm) - 1)
    for i, pt in enumerate(points_mm):
        ns.points[i].co = (pt[0] * MM, pt[1] * MM, pt[2] * MM, 1.0)
    ns.use_endpoint_u = True
    ns.order_u = min(4, len(points_mm))
    obj = bpy.data.objects.new(name, curve)
    link_obj(obj, col)
    assign_mat(obj, mat)
    return obj


def boolean_cut(target_obj, cutter_obj):
    mod = target_obj.modifiers.new("BoolCut", "BOOLEAN")
    mod.operation = "DIFFERENCE"
    mod.solver = "FAST"
    mod.object = cutter_obj
    bpy.context.view_layer.objects.active = target_obj
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(cutter_obj, do_unlink=True)


# ============================================================================
# 4. Component Builders
# ============================================================================
def build_chassis_and_drivetrain(mats, col):
    r_c = 18.0
    hx, hy = CHASSIS_L / 2.0, CHASSIS_W / 2.0
    pts = []
    for cx, cy, a0, a1 in [
        (hx - r_c, hy - r_c, 0, 90),
        (-hx + r_c, hy - r_c, 90, 180),
        (-hx + r_c, -hy + r_c, 180, 270),
        (hx - r_c, -hy + r_c, 270, 360),
    ]:
        for step in range(9):
            a = math.radians(a0 + (a1 - a0) * step / 8.0)
            pts.append((cx + r_c * math.cos(a), cy + r_c * math.sin(a)))

    mesh = bpy.data.meshes.new("Chassis_Deck")
    bm = bmesh.new()
    verts = [bm.verts.new((x * MM, y * MM, DECK_Z0 * MM)) for x, y in pts]
    face = bm.faces.new(verts)
    res = bmesh.ops.extrude_face_region(bm, geom=[face])
    top_verts = [e for e in res["geom"] if isinstance(e, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, vec=(0, 0, DECK_T * MM), verts=top_verts)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()

    deck = bpy.data.objects.new("Chassis_Deck", mesh)
    link_obj(deck, col)
    assign_mat(deck, mats["chassis"])

    c_mesh = bpy.data.meshes.new("Deck_Cutters")
    cbm = bmesh.new()

    def add_cut_box(cx, cy, sx, sy):
        ret = bmesh.ops.create_cube(cbm, size=1.0)
        bmesh.ops.scale(cbm, vec=(sx * MM, sy * MM, (DECK_T + 8.0) * MM), verts=ret["verts"])
        bmesh.ops.translate(cbm, vec=(cx * MM, cy * MM, (DECK_Z0 + DECK_T / 2) * MM), verts=ret["verts"])

    def add_cut_cyl(cx, cy, r, segs=14):
        ret = bmesh.ops.create_cone(
            cbm, cap_ends=True, cap_tris=False, segments=segs,
            radius1=r * MM, radius2=r * MM, depth=(DECK_T + 8.0) * MM,
        )
        bmesh.ops.translate(cbm, vec=(cx * MM, cy * MM, (DECK_Z0 + DECK_T / 2) * MM), verts=ret["verts"])

    # Rear wheel-well cutouts
    add_cut_box(WHEEL_X, WHEEL_Y + 4.0, 76.0, 44.0)
    add_cut_box(WHEEL_X, -WHEEL_Y - 4.0, 76.0, 44.0)

    # Central longitudinal ventilation / cable slots
    for sx in [-48.0, -24.0, 0.0, 24.0, 48.0]:
        add_cut_box(sx, 54.0, 7.0, 34.0)
        add_cut_box(sx, -54.0, 7.0, 34.0)
    for sy in [-24.0, 0.0, 24.0]:
        add_cut_box(-52.0, sy, 28.0, 7.5)
        add_cut_box(42.0, sy, 28.0, 7.5)

    # Signature WHEELTEC mounting hole arrays
    for ix in range(-6, 7):
        x = ix * 22.0
        for y in [-108.0, 108.0]:
            if abs(x - WHEEL_X) > 46.0:
                add_cut_cyl(x, y, 2.0, segs=12)
    for x in [72.0, 88.0, 104.0, 120.0, 136.0]:
        for y in [-84.0, -64.0, -44.0, -24.0, 24.0, 44.0, 64.0, 84.0]:
            add_cut_cyl(x, y, 2.1, segs=12)
    add_cut_cyl(62.0, 36.0, 6.5, segs=18)
    add_cut_cyl(62.0, -36.0, 6.5, segs=18)
    add_cut_cyl(-115.0, 0.0, 8.0, segs=18)
    for y in [-82.0, -62.0, -42.0, 42.0, 62.0, 82.0]:
        add_cut_cyl(-146.0, y, 2.1, segs=12)

    cbm.to_mesh(c_mesh)
    cbm.free()
    cutter = bpy.data.objects.new("Deck_Cutters", c_mesh)
    link_obj(cutter, col)
    boolean_cut(deck, cutter)
    add_bevel(deck, width_mm=0.35, segments=2)

    # Rear drive wheels & MG513 motors
    for side, sgn in [("L", 1.0), ("R", -1.0)]:
        motor_z = WHEEL_R - 7.0
        create_cylinder(f"DriveMotor_{side}", 12.5, 48.0, (WHEEL_X, sgn * 50.0, motor_z), mats["motor_body"], col, rot_deg=(90, 0, 0), segs=28)
        create_cylinder(f"DriveEncoder_{side}", 12.2, 8.0, (WHEEL_X, sgn * 22.0, motor_z), mats["acrylic_gloss"], col, rot_deg=(90, 0, 0), segs=24)
        create_cylinder(f"DriveGearbox_{side}", 12.6, 16.0, (WHEEL_X, sgn * 78.0, motor_z), mats["aluminum_sand"], col, rot_deg=(90, 0, 0), segs=24)
        create_box(f"DriveBracket_{side}", (28.0, 3.5, 22.0), (WHEEL_X, sgn * 84.0, 27.0), mats["bracket_black"], col)
        create_cylinder(f"DriveAxle_{side}", 3.0, 12.0, (WHEEL_X, sgn * 90.0, WHEEL_R), mats["stainless"], col, rot_deg=(90, 0, 0), segs=20)
        create_cylinder(f"DriveHex_{side}", 7.0, 8.0, (WHEEL_X, sgn * 93.0, WHEEL_R), mats["brass"], col, rot_deg=(90, 0, 0), segs=6, bevel_mm=0.15)

        t_mesh = bpy.data.meshes.new(f"Tire_{side}")
        tbm = bmesh.new()
        segs = 64
        r_out = WHEEL_R * MM
        r_in = 22.5 * MM
        hw = (WHEEL_W * 0.5) * MM
        uv_layer = tbm.loops.layers.uv.new("UVMap")

        ring_f_out = [tbm.verts.new((r_out * math.cos(2 * math.pi * i / segs), hw, r_out * math.sin(2 * math.pi * i / segs))) for i in range(segs)]
        ring_b_out = [tbm.verts.new((r_out * math.cos(2 * math.pi * i / segs), -hw, r_out * math.sin(2 * math.pi * i / segs))) for i in range(segs)]
        ring_f_in = [tbm.verts.new((r_in * math.cos(2 * math.pi * i / segs), hw * 0.92, r_in * math.sin(2 * math.pi * i / segs))) for i in range(segs)]
        ring_b_in = [tbm.verts.new((r_in * math.cos(2 * math.pi * i / segs), -hw * 0.92, r_in * math.sin(2 * math.pi * i / segs))) for i in range(segs)]

        for i in range(segs):
            j = (i + 1) % segs
            f = tbm.faces.new([ring_b_out[i], ring_f_out[i], ring_f_out[j], ring_b_out[j]])
            f.material_index = 0
            u0 = (i / segs) * 2.0
            u1 = ((i + 1) / segs) * 2.0
            for lp, uv in zip(f.loops, [(u0, 0.0), (u0, 1.0), (u1, 1.0), (u1, 0.0)]):
                lp[uv_layer].uv = uv
            for quad in [
                [ring_f_out[i], ring_f_in[i], ring_f_in[j], ring_f_out[j]],
                [ring_b_in[i], ring_b_out[i], ring_b_out[j], ring_b_in[j]],
                [ring_f_in[i], ring_b_in[i], ring_b_in[j], ring_f_in[j]],
            ]:
                fs = tbm.faces.new(quad)
                fs.material_index = 1
                for lp in fs.loops:
                    lp[uv_layer].uv = (0.0, 0.0)

        bmesh.ops.recalc_face_normals(tbm, faces=tbm.faces)
        tbm.to_mesh(t_mesh)
        tbm.free()
        tire = bpy.data.objects.new(f"Tire_{side}", t_mesh)
        tire.location = (WHEEL_X * MM, (sgn * WHEEL_Y) * MM, WHEEL_R * MM)
        link_obj(tire, col)
        tire.data.materials.append(mats["rubber"])
        tire.data.materials.append(mats["rubber_plain"])
        set_smooth(tire, True)

        create_cylinder(f"WheelHub_{side}", 9.5, 22.0, (WHEEL_X, sgn * WHEEL_Y, WHEEL_R), mats["wheel_rim"], col, rot_deg=(90, 0, 0), segs=24)
        create_cylinder(f"WheelRimInner_{side}", 22.8, 22.0, (WHEEL_X, sgn * WHEEL_Y, WHEEL_R), mats["wheel_rim"], col, rot_deg=(90, 0, 0), segs=36, bevel_mm=0.3)
        outer_y = sgn * (WHEEL_Y + 9.5)
        create_cylinder(f"WheelCenterCap_{side}", 6.5, 4.0, (WHEEL_X, sgn * (WHEEL_Y + 11.2), WHEEL_R), mats["stainless"], col, rot_deg=(90, 0, 0), segs=18)
        for k in range(8):
            ang = k * 45.0
            sx = WHEEL_X + 15.0 * math.cos(math.radians(ang))
            sz = WHEEL_R + 15.0 * math.sin(math.radians(ang))
            create_box(f"WheelSpoke_{side}_{k}", (14.0, 4.0, 3.2), (sx, outer_y, sz), mats["wheel_rim"], col, rot_deg=(0, -ang, 0), bevel_mm=0.25)

    # Front swivel caster
    create_box("Caster_TopPlate", (32.0, 26.0, 3.0), (CASTER_X, 0.0, DECK_Z0 - 1.5), mats["stainless"], col, bevel_mm=0.4)
    for dx in (-11.0, 11.0):
        for dy in (-8.5, 8.5):
            create_screw(f"CasterBolt_{dx}_{dy}", (CASTER_X + dx, dy, DECK_Z1 + 0.8), (0, 0, 0), 2.2, 1.6, mats["stainless"], col)
    create_cylinder("Caster_SwivelRing", 11.5, 4.5, (CASTER_X, 0.0, DECK_Z0 - 5.2), mats["stainless"], col, segs=24)
    fork_x = CASTER_X - 5.5
    for sgn in (-1.0, 1.0):
        create_box(f"Caster_Fork_{sgn}", (13.0, 2.5, 22.0), (fork_x + 2.0, sgn * 8.5, 22.5), mats["stainless"], col, rot_deg=(0, 18.0, 0), bevel_mm=0.3)
    create_cylinder("Caster_Axle", 2.5, 21.0, (fork_x, 0.0, CASTER_WHEEL_R), mats["stainless"], col, rot_deg=(90, 0, 0), segs=16)
    create_cylinder("Caster_Wheel", CASTER_WHEEL_R, 12.5, (fork_x, 0.0, CASTER_WHEEL_R), mats["rubber_plain"], col, rot_deg=(90, 0, 0), segs=32, bevel_mm=1.2)

    # 8-Channel Grayscale Line Sensor + signature blue underglow LEDs
    for sgn in (-1.0, 1.0):
        create_cylinder(f"GrayStandoff_{sgn}", 2.6, 22.0, (78.0, sgn * 44.0, 27.0), mats["brass"], col, segs=6, bevel_mm=0.1)
    create_box("Grayscale_PCB", (18.0, 116.0, 2.4), (78.0, 0.0, 15.0), mats["pcb_blue_plain"], col, bevel_mm=0.2)
    for i in range(8):
        gy = -49.0 + i * 14.0
        create_cylinder(f"GrayProbe_{i}", 2.6, 4.5, (78.0, gy, 11.8), mats["ic_black"], col, segs=16)
        if i in (2, 5):
            create_box(f"GrayLED_{i}", (2.4, 2.4, 1.4), (76.0, gy, 16.8), mats["led_blue"], col, bevel_mm=0.1)


def build_stepper_and_four_bar(mats, col):
    # 1. Black anodized 42 stepper L-bracket with side gussets
    create_box("StepperBracket_Base", (52.0, 44.0, 3.5), (X_MOTOR, -16.0, DECK_Z1 + 1.75), mats["bracket_black"], col, bevel_mm=0.4)
    create_box("StepperBracket_Vert", (50.0, BRACKET_T, 54.0), (X_MOTOR, MOTOR_FRONT_Y + BRACKET_T / 2.0, DECK_Z1 + 27.0), mats["bracket_black"], col, bevel_mm=0.4)
    for sgn in (-1.0, 1.0):
        create_box(f"StepperBracket_Gusset_{sgn}", (3.2, 24.0, 36.0), (X_MOTOR + sgn * 23.4, -10.0, DECK_Z1 + 19.5), mats["bracket_black"], col, bevel_mm=0.3)
    for dx in (-18.0, 18.0):
        for dy in (-32.0, -8.0):
            create_screw(f"BracketMountScrew_{dx}_{dy}", (X_MOTOR + dx, dy, DECK_Z1 + 4.2), (0, 0, 0), 2.4, 1.8, mats["stainless"], col)

    # 2. ZhangDaTou X42S V2.0B NEMA 17 Closed-Loop Stepper
    body_len = 38.0
    body_cy = MOTOR_FRONT_Y - body_len / 2.0
    create_box("X42S_Body", (MOTOR_BODY, body_len, MOTOR_BODY), (X_MOTOR, body_cy, Z_MOTOR), mats["motor_body"], col, bevel_mm=2.4)
    create_box("X42S_StatorBand", (MOTOR_BODY + 0.3, 14.0, MOTOR_BODY + 0.3), (X_MOTOR, body_cy, Z_MOTOR), mats["aluminum_sand"], col, bevel_mm=2.2)
    create_cylinder("X42S_FrontBoss", 11.0, 2.2, (X_MOTOR, MOTOR_FRONT_Y + BRACKET_T + 1.0, Z_MOTOR), mats["aluminum_sand"], col, rot_deg=(90, 0, 0), segs=28)
    for dx in (-15.5, 15.5):
        for dz in (-15.5, 15.5):
            create_screw(f"X42S_FaceScrew_{dx}_{dz}", (X_MOTOR + dx, MOTOR_FRONT_Y + BRACKET_T + 1.2, Z_MOTOR + dz), (90, 0, 0), 2.5, 1.8, mats["stainless"], col)

    # Rear closed-loop driver enclosure + micro OLED ("0.0 deg / 0.00err / 0clk")
    drv_len = 16.0
    drv_cy = MOTOR_FRONT_Y - body_len - drv_len / 2.0
    create_box("X42S_ClosedLoopBack", (41.5, drv_len, 41.5), (X_MOTOR, drv_cy, Z_MOTOR), mats["acrylic_gloss"], col, bevel_mm=1.6)
    create_textured_quad_box(
        "X42S_RearOLED",
        (24.0, 1.4, 14.0),
        (X_MOTOR, MOTOR_FRONT_Y - body_len - drv_len - 0.6, Z_MOTOR + 2.0),
        mats["x42s_oled"],
        mats["ic_black"],
        col,
        top_face_axis="-Y",
    )
    create_box("X42S_ConnTop", (16.0, 8.0, 6.5), (X_MOTOR, drv_cy + 1.0, Z_MOTOR + 23.0), mats["jst_white"], col, bevel_mm=0.3)
    create_box("X42S_ConnSide", (6.0, 8.5, 14.0), (X_MOTOR - 22.5, drv_cy + 1.0, Z_MOTOR + 3.0), mats["jst_white"], col, bevel_mm=0.3)

    # 3. Silver Sandblasted Aluminum 5mm Clamping Flange Coupler
    coupler_cy = MOTOR_FRONT_Y + BRACKET_T + COUPLER_LEN / 2.0
    create_cylinder("FlangeCoupler_Hub", 13.0, COUPLER_LEN, (X_MOTOR, coupler_cy, Z_MOTOR), mats["aluminum_sand"], col, rot_deg=(90, 0, 0), segs=40, bevel_mm=0.6)
    create_box("FlangeCoupler_Slit", (2.0, 12.0, 10.0), (X_MOTOR, coupler_cy, Z_MOTOR + 9.0), mats["ic_black"], col, bevel_mm=0.1)
    create_cylinder("MotorShaft_Tip", 2.5, 24.0, (X_MOTOR, coupler_cy + 4.0, Z_MOTOR), mats["stainless"], col, rot_deg=(90, 0, 0), segs=20)

    # 4. 5mm Black Glossy Acrylic Tapered Crank Arm (L1 = 35.0 mm)
    r_hub, r_tip = 13.5, 6.5
    c_mesh = bpy.data.meshes.new("Crank_Arm")
    bm = bmesh.new()
    alpha = math.acos((r_hub - r_tip) / L1_CRANK)
    prof = []
    for i in range(25):
        a = alpha + (2.0 * math.pi - 2.0 * alpha) * (i / 24.0)
        prof.append((r_hub * math.cos(a), r_hub * math.sin(a)))
    for i in range(17):
        a = -alpha + (2.0 * alpha) * (i / 16.0)
        prof.append((L1_CRANK + r_tip * math.cos(a), r_tip * math.sin(a)))
    vs = [bm.verts.new((px * MM, 0.0, pz * MM)) for px, pz in prof]
    f = bm.faces.new(vs)
    res = bmesh.ops.extrude_face_region(bm, geom=[f])
    ev = [e for e in res["geom"] if isinstance(e, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, vec=(0.0, LINK_T * MM, 0.0), verts=ev)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(c_mesh)
    bm.free()

    crank = bpy.data.objects.new("Crank_Arm", c_mesh)
    crank.location = (X_MOTOR * MM, CRANK_Y0 * MM, Z_MOTOR * MM)
    crank.rotation_euler = (0.0, -_phi0, 0.0)
    link_obj(crank, col)
    assign_mat(crank, mats["acrylic_gloss"])
    add_bevel(crank, width_mm=0.35, segments=2)

    for k in range(4):
        ang = math.radians(k * 90.0 + 45.0)
        sx = X_MOTOR + 8.5 * math.cos(ang)
        sz = Z_MOTOR + 8.5 * math.sin(ang)
        create_screw(f"CrankHubScrew_{k}", (sx, CRANK_Y0 + LINK_T + 0.9, sz), (90, 0, 0), 2.1, 1.6, mats["stainless"], col)

    # 5. 5mm Black Glossy Acrylic Connecting Rod (L2 = 55.5 mm)
    r_rod = 6.2
    r_mesh = bpy.data.meshes.new("Connecting_Rod")
    bm = bmesh.new()
    prof = []
    for i in range(17):
        a = math.pi / 2.0 + math.pi * (i / 16.0)
        prof.append((r_rod * math.cos(a), r_rod * math.sin(a)))
    for i in range(17):
        a = -math.pi / 2.0 + math.pi * (i / 16.0)
        prof.append((L2_ROD + r_rod * math.cos(a), r_rod * math.sin(a)))
    vs = [bm.verts.new((px * MM, 0.0, pz * MM)) for px, pz in prof]
    f = bm.faces.new(vs)
    res = bmesh.ops.extrude_face_region(bm, geom=[f])
    ev = [e for e in res["geom"] if isinstance(e, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, vec=(0.0, LINK_T * MM, 0.0), verts=ev)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(r_mesh)
    bm.free()

    rod = bpy.data.objects.new("Connecting_Rod", r_mesh)
    rod.location = (X_CRANK_PIN * MM, ROD_Y0 * MM, Z_CRANK_PIN * MM)
    rod.rotation_euler = (0.0, -ROD_ANGLE_RAD, 0.0)
    link_obj(rod, col)
    assign_mat(rod, mats["acrylic_gloss"])
    add_bevel(rod, width_mm=0.35, segments=2)

    create_screw("CrankPin_Screw", (X_CRANK_PIN, ROD_Y0 + LINK_T + 1.4, Z_CRANK_PIN), (90, 0, 0), 3.2, 2.4, mats["stainless"], col)
    create_cylinder("CrankPin_Nut", 3.4, 3.0, (X_CRANK_PIN, CRANK_Y0 - 1.6, Z_CRANK_PIN), mats["stainless"], col, rot_deg=(90, 0, 0), segs=6, bevel_mm=0.2)
    create_screw("CapPin_Screw", (X_CAP_PIN, ROD_Y0 + LINK_T + 1.4, Z_CAP_PIN), (90, 0, 0), 3.2, 2.4, mats["stainless"], col)

    # 6. White 3D-Printed Front Pipe End-Cap
    create_box("FrontPipeCap_Body", (20.0, 26.0, 25.0), (X_CAP_PIN, 0.0, Z_PIPE_CENTER + 0.5), mats["white_3dp"], col, bevel_mm=0.8)
    create_box("FrontPipeCap_Clevis", (15.0, ROD_Y0 + 8.0, 14.0), (X_CAP_PIN, (ROD_Y0 - 8.0) / 2.0, Z_CAP_PIN + 2.0), mats["white_3dp"], col, bevel_mm=0.6)


def build_ppr_pipe_ruler_ball_and_hinge(mats, col):
    pipe_x0 = X_PIVOT
    pipe_len = BEAM_LENGTH

    def make_trough_shell(name, r_in_mm, r_out_mm, x0_mm, length_mm, deg_start, deg_end, mat, segs=36):
        mesh = bpy.data.meshes.new(name)
        bm = bmesh.new()
        pts_in, pts_out = [], []
        for i in range(segs + 1):
            a = math.radians(deg_start + (deg_end - deg_start) * i / segs)
            pts_in.append((r_in_mm * math.sin(a), Z_PIPE_CENTER - r_in_mm * math.cos(a)))
            pts_out.append((r_out_mm * math.sin(a), Z_PIPE_CENTER - r_out_mm * math.cos(a)))
        profile = pts_out + list(reversed(pts_in))
        v_front = [bm.verts.new((x0_mm * MM, y * MM, z * MM)) for y, z in profile]
        f = bm.faces.new(v_front)
        res = bmesh.ops.extrude_face_region(bm, geom=[f])
        ev = [e for e in res["geom"] if isinstance(e, bmesh.types.BMVert)]
        bmesh.ops.translate(bm, vec=(length_mm * MM, 0.0, 0.0), verts=ev)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        bm.to_mesh(mesh)
        bm.free()
        obj = bpy.data.objects.new(name, mesh)
        link_obj(obj, col)
        assign_mat(obj, mat)
        set_smooth(obj, True)
        return obj

    make_trough_shell("PPR_Pipe_White", PIPE_IR + 0.35, PIPE_OR, pipe_x0, pipe_len, -118.0, 118.0, mats["ppr_white"], segs=40)
    make_trough_shell("PPR_Green_Trough", PIPE_IR, PIPE_IR + 0.45, pipe_x0 + 1.0, pipe_len - 2.0, -116.0, 116.0, mats["green_trough"], segs=36)

    # Horizontal white centimeter ruler paper strip laid flat along the -Y top lip of the PPR pipe!
    # Matches real photos (xh4bek / eadq5r / n0d8fw): ticks hug the green trough edge (+Y side of ruler),
    # numbers extend outward (-Y side), flush horizontally at Z_PIPE_CENTER + 5.0 mm.
    ruler_w = 14.0
    create_textured_quad_box(
        "PPR_Centimeter_Ruler",
        (pipe_len - 16.0, ruler_w, 0.7),
        (BALL_X, -(PIPE_IR + ruler_w * 0.5 - 0.6), Z_PIPE_CENTER + 5.1),
        mats["ruler"],
        mats["ppr_white"],
        col,
        rot_deg=(0.0, 0.0, 180.0),
        top_face_axis="+Z",
    )

    # Mirror-chrome Ø10 mm steel ball resting at 0 cm center
    b_mesh = bpy.data.meshes.new("Chrome_Steel_Ball")
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=48, v_segments=32, radius=BALL_R * MM)
    bm.to_mesh(b_mesh)
    bm.free()
    ball = bpy.data.objects.new("Chrome_Steel_Ball", b_mesh)
    ball.location = (BALL_X * MM, 0.0, BALL_Z * MM)
    link_obj(ball, col)
    assign_mat(ball, mats["chrome_ball"])
    set_smooth(ball, True)

    # Rear Stainless Pivot Post + 4-Hole Flange Base + Centered 6-Hole Butt Hinge
    post_x = X_PIVOT - 8.0
    post_h = (Z_PIPE_CENTER + 16.0) - DECK_Z1
    create_cylinder("RearPost_Flange", 14.0, 4.0, (post_x, 0.0, DECK_Z1 + 2.0), mats["stainless"], col, segs=32, bevel_mm=0.4)
    create_cylinder("RearPost_Collar", 6.8, 10.0, (post_x, 0.0, DECK_Z1 + 8.0), mats["stainless"], col, segs=24, bevel_mm=0.3)
    for k in range(4):
        a = math.radians(k * 90.0 + 45.0)
        create_screw(f"RearFlangeScrew_{k}", (post_x + 9.8 * math.cos(a), 9.8 * math.sin(a), DECK_Z1 + 4.8), (0, 0, 0), 1.9, 1.5, mats["stainless"], col)
    create_cylinder("RearPost_Shaft", 3.2, post_h, (post_x, 0.0, DECK_Z1 + post_h / 2.0), mats["stainless"], col, segs=24, bevel_mm=0.3)

    # 6-hole stainless butt hinge centered cleanly on post_x
    hinge_z = Z_PIPE_CENTER - PIPE_OR - 1.2
    create_cylinder("RearHinge_Knuckle", 4.0, 38.0, (post_x, 0.0, hinge_z + 2.0), mats["stainless"], col, rot_deg=(90, 0, 0), segs=24)
    create_box("RearHinge_LeafA", (11.0, 38.0, 2.2), (post_x - 6.5, 0.0, hinge_z + 1.0), mats["stainless"], col, bevel_mm=0.3)
    create_box("RearHinge_LeafB", (22.0, 38.0, 2.2), (post_x + 12.0, 0.0, hinge_z + 1.0), mats["stainless"], col, bevel_mm=0.3)
    for dy in (-12.0, 0.0, 12.0):
        create_screw(f"HingeScrewA_{dy}", (post_x - 7.5, dy, hinge_z + 2.7), (0, 0, 0), 1.7, 1.2, mats["ic_black"], col)
        create_screw(f"HingeScrewB_{dy}", (post_x + 14.0, dy, hinge_z + 2.7), (0, 0, 0), 1.7, 1.2, mats["stainless"], col)


def build_electronics_stack(mats, col):
    pcb_cx, pcb_cy = -14.0, 2.0
    pcb_w, pcb_h = 104.0, 82.0
    pcb_z = DECK_Z1 + 14.0

    for dx in (-45.0, 45.0):
        for dy in (-35.0, 35.0):
            create_cylinder(f"PCB_Standoff_{dx}_{dy}", 2.8, 14.0, (pcb_cx + dx, pcb_cy + dy, DECK_Z1 + 7.0), mats["brass"], col, segs=6, bevel_mm=0.1)

    create_textured_quad_box(
        "Carrier_PCB_Blue", (pcb_w, pcb_h, 2.0), (pcb_cx, pcb_cy, pcb_z),
        mats["pcb_blue"], mats["pcb_blue_plain"], col, top_face_axis="+Z",
    )

    # White LCSC Tianmengxing MSPM0G3507
    mcu_cx, mcu_cy = pcb_cx + 4.0, pcb_cy + 8.0
    mcu_z = pcb_z + 10.5
    for sgn in (-1.0, 1.0):
        create_box(f"MCU_Header_{sgn}", (54.0, 3.0, 8.5), (mcu_cx, mcu_cy + sgn * 14.0, pcb_z + 5.2), mats["ic_black"], col, bevel_mm=0.15)
    create_textured_quad_box(
        "MSPM0_Tianmengxing", (68.0, 34.0, 1.8), (mcu_cx, mcu_cy, mcu_z),
        mats["mspm0_top"], mats["pcb_white"], col, top_face_axis="+Z",
    )
    create_box("MSPM0_USBC", (8.5, 9.0, 3.4), (mcu_cx + 30.5, mcu_cy, mcu_z + 2.4), mats["stainless"], col, bevel_mm=0.5)
    create_box("MSPM0_Chip", (10.5, 10.5, 1.5), (mcu_cx, mcu_cy, mcu_z + 1.5), mats["ic_black"], col, bevel_mm=0.2)
    for k, by in enumerate([-5.5, 5.5]):
        create_box(f"MSPM0_Btn_{k}", (4.2, 3.2, 2.2), (mcu_cx - 22.0, mcu_cy + by, mcu_z + 1.8), mats["white_3dp"], col, bevel_mm=0.2)
    for i in range(16):
        px = mcu_cx - 24.0 + i * 3.2
        for sgn in (-1.0, 1.0):
            create_box(f"MCUPin_{i}_{sgn}", (0.7, 0.7, 3.0), (px, mcu_cy + sgn * 14.0, mcu_z + 1.6), mats["brass"], col, bevel_mm=0.05)

    # Red TB6612 Motor Driver
    drv_cx, drv_cy = pcb_cx - 34.0, pcb_cy - 18.0
    create_box("Red_Driver_Board", (22.0, 20.0, 1.8), (drv_cx, drv_cy, pcb_z + 7.5), mats["pcb_red"], col, bevel_mm=0.2)
    create_box("Red_Driver_IC", (8.0, 8.0, 1.6), (drv_cx, drv_cy, pcb_z + 9.2), mats["ic_black"], col, bevel_mm=0.15)
    for sgn in (-1.0, 1.0):
        create_box(f"RedDrv_Hdr_{sgn}", (18.0, 2.5, 6.0), (drv_cx, drv_cy + sgn * 8.0, pcb_z + 4.0), mats["ic_black"], col, bevel_mm=0.1)

    # DC-DC Buck Regulator + 2 silver electrolytic caps
    buck_cx, buck_cy = pcb_cx + 22.0, pcb_cy - 28.0
    create_box("Buck_PCB", (38.0, 20.0, 1.8), (buck_cx, buck_cy, pcb_z + 6.0), mats["pcb_blue_plain"], col, bevel_mm=0.2)
    for dx in (-11.0, 11.0):
        create_cylinder(f"Buck_Cap_{dx}", 4.2, 10.5, (buck_cx + dx, buck_cy, pcb_z + 12.2), mats["aluminum_sand"], col, segs=24, bevel_mm=0.4)
    create_box("Buck_Inductor", (11.0, 11.0, 6.5), (buck_cx, buck_cy, pcb_z + 10.2), mats["ic_black"], col, bevel_mm=0.5)

    # Yellow XT60 Power Connector
    xt_cx, xt_cy = pcb_cx - 8.0, pcb_cy - 38.0
    create_box("XT60_Yellow", (15.5, 16.0, 8.5), (xt_cx, xt_cy, pcb_z + 5.2), mats["xt60_yellow"], col, bevel_mm=0.6)

    # Glowing 0.96" Dual-Color Yellow/Cyan OLED Display
    oled_cx, oled_cy = pcb_cx - 38.0, pcb_cy + 34.0
    create_box("OLED_BluePCB", (27.5, 27.5, 1.6), (oled_cx, oled_cy, pcb_z + 7.5), mats["pcb_blue_plain"], col, bevel_mm=0.2)
    create_textured_quad_box(
        "OLED_GlassScreen", (25.0, 15.0, 1.4), (oled_cx, oled_cy, pcb_z + 9.0),
        mats["oled_screen"], mats["ic_black"], col, rot_deg=(0, 0, 90), top_face_axis="+Z",
    )
    create_box("OLED_Header", (11.0, 2.8, 6.0), (oled_cx + 10.5, oled_cy, pcb_z + 4.2), mats["ic_black"], col, bevel_mm=0.1)

    # Rear white XH connectors + 2 neat curved flat ribbon cables
    for dy in (-10.0, 10.0):
        create_box(f"Carrier_WhiteConn_{dy}", (7.0, 16.0, 6.5), (pcb_cx - 48.0, pcb_cy + dy, pcb_z + 4.2), mats["jst_white"], col, bevel_mm=0.25)
    create_flat_ribbon(
        "Ribbon_Cable_A",
        [(pcb_cx - 51.0, pcb_cy + 10.0, pcb_z + 4.2), (pcb_cx - 72.0, pcb_cy + 16.0, pcb_z + 6.0), (pcb_cx - 84.0, pcb_cy + 28.0, DECK_Z1 + 7.0), (pcb_cx - 70.0, pcb_cy + 46.0, DECK_Z1 + 3.0)],
        11.0, 1.2, mats["ribbon_white"], col,
    )
    create_flat_ribbon(
        "Ribbon_Cable_B",
        [(pcb_cx - 51.0, pcb_cy - 10.0, pcb_z + 4.2), (pcb_cx - 76.0, pcb_cy - 14.0, pcb_z + 3.0), (pcb_cx - 86.0, pcb_cy - 26.0, DECK_Z1 + 5.0), (pcb_cx - 74.0, pcb_cy - 44.0, DECK_Z1 + 3.0)],
        11.0, 1.2, mats["ribbon_white"], col,
    )

    # Blue 12V LiPo Battery Pack + Spec Sticker
    bat_cx, bat_cy = -95.0, -56.0
    create_box("Battery_12V_Pack", (68.0, 42.0, 20.0), (bat_cx, bat_cy, DECK_Z1 + 10.2), mats["battery_blue"], col, bevel_mm=2.4)
    create_textured_quad_box(
        "Battery_SpecLabel", (52.0, 26.0, 0.6), (bat_cx + 2.0, bat_cy, DECK_Z1 + 20.4),
        mats["battery_label"], mats["pcb_white"], col, rot_deg=(0, 0, -18), top_face_axis="+Z",
    )
    create_wire("PowerWire_Red", [(bat_cx + 32, bat_cy + 6, DECK_Z1 + 14), (bat_cx + 50, bat_cy + 14, DECK_Z1 + 22), (xt_cx - 6, xt_cy - 2, pcb_z + 6)], 1.6, mats["wire_red"], col)
    create_wire("PowerWire_Blk", [(bat_cx + 32, bat_cy - 4, DECK_Z1 + 12), (bat_cx + 52, bat_cy + 4, DECK_Z1 + 18), (xt_cx - 6, xt_cy + 4, pcb_z + 4)], 1.6, mats["wire_black"], col)

    # Transparent Acrylic-Cased Side Module + QC PASS sticker (shifted slightly forward so clearly visible in hero view!)
    mod_cx, mod_cy = 18.0, 74.0
    create_box("SideModule_InnerPCB", (38.0, 14.0, 2.0), (mod_cx, mod_cy, DECK_Z1 + 4.5), mats["ic_black"], col, rot_deg=(0, 0, 18), bevel_mm=0.2)
    create_box("SideModule_ClearCase", (44.0, 18.0, 11.5), (mod_cx, mod_cy, DECK_Z1 + 6.0), mats["clear_acrylic"], col, rot_deg=(0, 0, 18), bevel_mm=0.8)
    create_textured_quad_box(
        "SideModule_QCPass", (11.0, 11.0, 0.4), (mod_cx - 8.0, mod_cy - 2.0, DECK_Z1 + 12.0),
        mats["qc_pass"], mats["pcb_white"], col, rot_deg=(0, 0, 18), top_face_axis="+Z",
    )
    # Black 4-pin DuPont female plug seated on MSPM0 header pins
    create_box("DuPont_4Pin_Plug", (10.5, 3.0, 9.5), (mcu_cx + 18.0, mcu_cy + 14.0, mcu_z + 5.5), mats["ic_black"], col, bevel_mm=0.2)
    # 4 gracefully separated DuPont wires curving from front of transparent module to MSPM0 front header!
    wire_specs = [
        ("Wire_DuPont_Red", mats["wire_red"], -3.2, 6.0, 0.0),
        ("Wire_DuPont_Org", mats["wire_orange"], -1.1, 10.0, 2.5),
        ("Wire_DuPont_Yel", mats["wire_yellow"], 1.1, 14.0, 5.0),
        ("Wire_DuPont_Brn", mats["wire_brown"], 3.2, 18.0, 7.5),
    ]
    for wname, wmat, dy_off, arch_x, z_off in wire_specs:
        create_wire(
            wname,
            [
                (mod_cx + 21.0, mod_cy + 5.0 + dy_off * 0.7, DECK_Z1 + 6.0),
                (mod_cx + 38.0 + arch_x * 0.4, mod_cy + 8.0 + dy_off * 1.4, DECK_Z1 + 16.0 + z_off * 0.5),
                (mcu_cx + 32.0 + arch_x * 0.25, mcu_cy + 26.0 + dy_off * 1.2, mcu_z + 16.0 + z_off * 0.4),
                (mcu_cx + 18.0 + dy_off * 1.1, mcu_cy + 14.0, mcu_z + 10.0),
            ],
            0.80,
            wmat,
            col,
        )

    # Stepper UART & power harness routed cleanly behind the stepper motor (ZERO clipping!)
    for idx, (wmat, dy) in enumerate([(mats["wire_red"], -3.0), (mats["wire_blue"], -1.0), (mats["wire_green"], 1.0), (mats["wire_black"], 3.0)]):
        create_wire(
            f"StepperWire_{idx}",
            [
                (X_MOTOR, -43.0 + dy, Z_MOTOR + 25.0),
                (X_MOTOR - 16.0, -54.0 + dy, Z_MOTOR + 22.0),
                (X_MOTOR - 46.0, -52.0 + dy, pcb_z + 18.0),
                (pcb_cx + 38.0, pcb_cy - 22.0 + dy, pcb_z + 4.0),
            ],
            0.82,
            wmat,
            col,
        )


def build_overhead_dual_k230_gantry(mats, col):
    g_h = GANTRY_Z - DECK_Z1

    # Left Pillar: White 4-fen PPR vertical riser (placed at X = -28 so it stays clean behind the front electronics in hero 3/4 view!)
    left_x = GANTRY_X - 18.0
    create_cylinder("GantryLeft_BaseFlange", 15.0, 5.0, (left_x, MAST_LEFT_Y, DECK_Z1 + 2.5), mats["white_3dp"], col, segs=32, bevel_mm=0.5)
    create_cylinder("GantryLeft_PPRRiser", 9.5, g_h, (left_x, MAST_LEFT_Y, DECK_Z1 + g_h / 2.0), mats["ppr_white"], col, segs=36, bevel_mm=0.5)
    create_cylinder("GantryLeft_TopCollar", 12.0, 10.0, (left_x, MAST_LEFT_Y, GANTRY_Z - 5.0), mats["white_3dp"], col, segs=28, bevel_mm=0.4)

    # Right Pillar: 4-hole machined flange + Ø8mm stainless mast
    right_x = GANTRY_X
    create_cylinder("GantryRight_Flange", 14.5, 4.0, (right_x, MAST_RIGHT_Y, DECK_Z1 + 2.0), mats["stainless"], col, segs=32, bevel_mm=0.4)
    create_cylinder("GantryRight_Collar", 7.2, 11.0, (right_x, MAST_RIGHT_Y, DECK_Z1 + 8.5), mats["stainless"], col, segs=24, bevel_mm=0.3)
    for k in range(4):
        a = math.radians(k * 90.0 + 45.0)
        create_screw(f"GantryRightScrew_{k}", (right_x + 10.0 * math.cos(a), MAST_RIGHT_Y + 10.0 * math.sin(a), DECK_Z1 + 4.8), (0, 0, 0), 1.8, 1.4, mats["stainless"], col)
    create_cylinder("GantryRight_Mast", 4.0, g_h + 16.0, (right_x, MAST_RIGHT_Y, DECK_Z1 + (g_h + 16.0) / 2.0), mats["stainless"], col, segs=24, bevel_mm=0.3)

    # Top crossbar & seamless left adapter bracket connecting left_x to GANTRY_X
    bar_len = (MAST_LEFT_Y - MAST_RIGHT_Y) + 28.0
    bar_cy = (MAST_LEFT_Y + MAST_RIGHT_Y) / 2.0
    create_box("Gantry_Crossbar", (28.0, bar_len, 4.0), (GANTRY_X, bar_cy, GANTRY_Z - 2.0), mats["bracket_black"], col, bevel_mm=0.5)
    create_box("Gantry_LeftArm", (44.0, 28.0, 4.0), ((left_x + GANTRY_X) / 2.0, MAST_LEFT_Y, GANTRY_Z - 2.0), mats["bracket_black"], col, bevel_mm=0.5)

    for side, y_pos in [("L", MAST_LEFT_Y - 14.0), ("R", MAST_RIGHT_Y + 14.0)]:
        create_cylinder(f"GantryClamp_Knuckle_{side}", 3.6, 28.0, (GANTRY_X, y_pos, GANTRY_Z + 4.5), mats["stainless"], col, rot_deg=(0, 90, 0), segs=20)
        create_box(f"GantryClamp_Bracket_{side}", (28.0, 12.0, 2.5), (GANTRY_X, y_pos, GANTRY_Z + 1.2), mats["stainless"], col, bevel_mm=0.25)

    # Twin Longitudinal Side-by-Side 01Studio CanMV K230 Boards
    for name, ky, screen_mat in [("K230_Vision_Main", +33.0, mats["k230_main"]), ("K230_Wireless_FPV", -33.0, mats["k230_fpv"])]:
        kx = GANTRY_X
        kz = GANTRY_Z + 8.0
        create_box(f"{name}_Frame", (92.0, 58.0, 10.0), (kx, ky, kz), mats["acrylic_gloss"], col, bevel_mm=1.2)
        create_box(f"{name}_Heatsink", (34.0, 60.0, 5.5), (kx - 4.0, ky, kz - 1.5), mats["motor_body"], col, bevel_mm=0.3)
        create_box(f"{name}_Bezel", (88.0, 54.5, 2.2), (kx, ky, kz + 5.8), mats["ic_black"], col, bevel_mm=0.4)
        # Portrait texture (640x960) on (48, 76) quad rotated -90 deg -> exact 76mm (X) x 48mm (Y) inside bezel!
        create_textured_quad_box(
            f"{name}_LCD", (48.0, 76.0, 0.8), (kx, ky, kz + 7.1),
            screen_mat, mats["ic_black"], col, rot_deg=(0, 0, -90), top_face_axis="+Z",
        )
        create_box(f"{name}_Tab", (6.0, 4.0, 0.4), (kx - 43.0, ky - 23.0, kz + 7.3), mats["screen_tab_green"], col, bevel_mm=0.1)

        lens_z = kz - 9.0
        create_box(f"{name}_CamHousing", (24.0, 24.0, 7.0), (kx, ky, lens_z + 2.5), mats["ic_black"], col, bevel_mm=0.6)
        create_cylinder(f"{name}_LensBarrel", 8.2, 10.0, (kx, ky, lens_z - 3.5), mats["motor_body"], col, segs=32, bevel_mm=0.5)
        create_cylinder(f"{name}_LensRing", 6.2, 2.5, (kx, ky, lens_z - 8.5), mats["aluminum_sand"], col, segs=28, bevel_mm=0.2)
        create_cylinder(f"{name}_LensGlass", 5.2, 1.2, (kx, ky, lens_z - 9.2), mats["lens_glass"], col, segs=28, bevel_mm=0.1)
        create_box(f"{name}_USBPlug", (12.0, 9.5, 5.5), (kx + 50.0, ky, kz), mats["jst_white"], col, bevel_mm=0.8)

    # Clean white USB power cable routed down the left white PPR riser
    create_wire(
        "K230_USB_Cable",
        [
            (GANTRY_X + 55.0, +33.0, GANTRY_Z + 8.0),
            (GANTRY_X + 46.0, +82.0, GANTRY_Z - 6.0),
            (left_x + 11.0, MAST_LEFT_Y + 9.0, GANTRY_Z - 38.0),
            (left_x + 10.0, MAST_LEFT_Y + 9.0, DECK_Z1 + 36.0),
            (left_x - 4.0, MAST_LEFT_Y - 14.0, DECK_Z1 + 12.0),
        ],
        1.6, mats["jst_white"], col,
    )
    # Clean black UART2 cable down the right stainless mast
    create_wire(
        "K230_UART_Cable",
        [
            (GANTRY_X + 55.0, -33.0, GANTRY_Z + 8.0),
            (GANTRY_X + 50.0, -78.0, GANTRY_Z - 12.0),
            (right_x + 6.0, MAST_RIGHT_Y - 6.0, GANTRY_Z - 48.0),
            (right_x + 5.0, MAST_RIGHT_Y - 6.0, DECK_Z1 + 30.0),
            (right_x + 10.0, -44.0, DECK_Z1 + 18.0),
        ],
        1.15, mats["wire_black"], col,
    )


# ============================================================================
# 5. Balanced Commercial Product Studio Environment & Cameras
# ============================================================================
def build_studio_environment(col):
    """Balanced WHEELTEC-style bright neutral-gray studio sweep with rich contrast & contact shadows."""
    bpy.ops.mesh.primitive_plane_add(size=8.0, location=(0.0, 0.0, 0.0))
    floor = bpy.context.active_object
    floor.name = "Studio_Floor"
    link_obj(floor, col)
    floor_mat = make_pbr_mat("Studio_Floor_Mat", (0.64, 0.66, 0.70), roughness=0.68)
    assign_mat(floor, floor_mat)

    world = bpy.data.worlds.new("Studio_World")
    bpy.context.scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    nt.nodes.clear()
    bg = nt.nodes.new("ShaderNodeBackground")
    bg.inputs["Color"].default_value = (0.72, 0.75, 0.80, 1.0)
    bg.inputs["Strength"].default_value = 0.34
    out = nt.nodes.new("ShaderNodeOutputWorld")
    nt.links.new(bg.outputs["Background"], out.inputs["Surface"])

    def add_area_light(name, loc_m, target_m, energy, size_x, size_y, color=(1.0, 1.0, 1.0), glossy=True):
        ldata = bpy.data.lights.new(name, type="AREA")
        ldata.shape = "RECTANGLE"
        ldata.size = size_x
        ldata.size_y = size_y
        ldata.energy = energy
        ldata.color = color
        lobj = bpy.data.objects.new(name, ldata)
        lobj.location = loc_m
        direction = Vector(target_m) - Vector(loc_m)
        lobj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        lobj.visible_glossy = glossy
        link_obj(lobj, col)
        return lobj

    target = (0.0, 0.0, 0.13)
    # Carefully metered 3-point commercial studio softboxes (Top_Strip glossy=False prevents flat glare on upward LCDs!)
    add_area_light("Key_Softbox", (0.95, 0.90, 0.95), target, energy=30.0, size_x=0.80, size_y=0.60, color=(1.0, 0.985, 0.96), glossy=True)
    add_area_light("Fill_Softbox", (0.70, -1.05, 0.60), target, energy=15.0, size_x=0.95, size_y=0.65, color=(0.90, 0.95, 1.0), glossy=True)
    add_area_light("Top_Strip", (-0.05, 0.05, 1.25), target, energy=18.0, size_x=0.85, size_y=0.45, color=(1.0, 1.0, 1.0), glossy=False)
    add_area_light("Back_Rim", (-1.05, -0.50, 0.70), target, energy=22.0, size_x=0.80, size_y=0.50, color=(0.94, 0.97, 1.0), glossy=True)


def configure_render_engine(samples=48, res_x=1400, res_y=940):
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.018
    scene.cycles.sample_clamp_direct = 8.0
    scene.cycles.sample_clamp_indirect = 3.5

    denoiser_items = [i.identifier for i in scene.cycles.bl_rna.properties["denoiser"].enum_items]
    if "OPENIMAGEDENOISE" in denoiser_items:
        scene.cycles.use_denoising = True
        scene.cycles.denoiser = "OPENIMAGEDENOISE"
    elif denoiser_items:
        scene.cycles.use_denoising = True
        scene.cycles.denoiser = denoiser_items[0]
    else:
        scene.cycles.use_denoising = False

    scene.cycles.max_bounces = 8
    scene.cycles.diffuse_bounces = 4
    scene.cycles.glossy_bounces = 4
    scene.cycles.transmission_bounces = 6
    scene.render.resolution_x = res_x
    scene.render.resolution_y = res_y
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"

    avail_vt = [i.identifier for i in scene.view_settings.bl_rna.properties["view_transform"].enum_items]
    scene.view_settings.view_transform = "AgX" if "AgX" in avail_vt else "Filmic"
    avail_looks = [i.identifier for i in scene.view_settings.bl_rna.properties["look"].enum_items]
    for candidate in ("AgX - Medium High Contrast", "Medium High Contrast", "None"):
        if candidate in avail_looks:
            scene.view_settings.look = candidate
            break
    scene.view_settings.exposure = -0.20


def make_camera(name, loc_mm, target_mm, col, lens=50.0, ortho_scale_mm=None):
    cdata = bpy.data.cameras.new(name)
    if ortho_scale_mm is not None:
        cdata.type = "ORTHO"
        cdata.ortho_scale = ortho_scale_mm * MM
    else:
        cdata.type = "PERSP"
        cdata.lens = lens
    cdata.clip_start = 0.005
    cdata.clip_end = 20.0
    cobj = bpy.data.objects.new(name, cdata)
    cobj.location = [v * MM for v in loc_mm]
    direction = Vector([v * MM for v in target_mm]) - Vector(cobj.location)
    cobj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
    link_obj(cobj, col)
    return cobj


def render_view(cam_obj, filename, res_x, res_y, samples):
    scene = bpy.context.scene
    scene.camera = cam_obj
    scene.render.resolution_x = res_x
    scene.render.resolution_y = res_y
    scene.cycles.samples = samples
    scene.render.filepath = os.path.join(RENDER_DIR, filename)
    bpy.ops.render.render(write_still=True)


def compose_four_view_sheet():
    from PIL import Image, ImageDraw, ImageFont

    panels = [
        ("v_left.png", "LEFT SIDE VIEW  (FOUR-BAR LINKAGE & BEAM)"),
        ("v_top.png", "TOP VIEW  (DUAL K230 & CHASSIS LAYOUT)"),
        ("v_front.png", "FRONT VIEW  (GANTRY & X42S STEPPER)"),
        ("v_iso.png", "ISOMETRIC 3/4 STUDIO VIEW"),
    ]
    imgs = [Image.open(os.path.join(RENDER_DIR, fn)) for fn, _ in panels]
    pw, ph = imgs[0].size
    pad = 16
    sheet = Image.new("RGB", (pw * 2 + pad * 3, ph * 2 + pad * 3), (218, 222, 228))
    draw = ImageDraw.Draw(sheet)

    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 19)
    except Exception:
        font = ImageFont.load_default()

    positions = [(pad, pad), (pw + pad * 2, pad), (pad, ph + pad * 2), (pw + pad * 2, ph + pad * 2)]
    for (im, (_, title)), (ox, oy) in zip(zip(imgs, panels), positions):
        sheet.paste(im, (ox, oy))
        draw.rectangle([ox, oy, ox + pw - 1, oy + ph - 1], outline=(176, 182, 194), width=2)
        bbox = draw.textbbox((0, 0), title, font=font)
        tw = bbox[2] - bbox[0]
        draw.rounded_rectangle([ox + 14, oy + 14, ox + 14 + tw + 26, oy + 48], radius=6, fill=(22, 28, 38))
        draw.text((ox + 27, oy + 20), title, fill=(242, 246, 252), font=font)

    out_path = os.path.join(RENDER_DIR, "04_four_views.png")
    sheet.save(out_path)
    print(f"Saved 4-view showcase sheet -> {out_path}")


# ============================================================================
# 6. Main Assembly & Render Pipeline
# ============================================================================
def main():
    reset_scene()
    col_chassis = new_collection("01_Chassis_Drivetrain")
    col_linkage = new_collection("02_Stepper_FourBar")
    col_beam = new_collection("03_PPR_Beam_Ball_Hinge")
    col_elec = new_collection("04_Electronics_Harness")
    col_gantry = new_collection("05_Dual_K230_Gantry")
    col_studio = new_collection("06_Studio_Lights_Cameras")

    mats = build_materials()

    build_chassis_and_drivetrain(mats, col_chassis)
    build_stepper_and_four_bar(mats, col_linkage)
    build_ppr_pipe_ruler_ball_and_hinge(mats, col_beam)
    build_electronics_stack(mats, col_elec)
    build_overhead_dual_k230_gantry(mats, col_gantry)
    build_studio_environment(col_studio)

    blend_path = os.path.join(SCRIPT_DIR, "26h_vehicle_remodel.blend")
    try:
        bpy.ops.file.make_paths_relative()
        bpy.ops.file.pack_all()
    except Exception:
        pass
    bpy.ops.wm.save_as_mainfile(filepath=blend_path)
    print(f"Saved Blender project -> {blend_path}")

    # Generous full-frame studio cameras (zero clipping of dual K230 gantry!)
    cam_hero = make_camera("Cam_Hero_3Q", (510.0, 460.0, 445.0), (-10.0, 0.0, 142.0), col_studio, lens=52.0)
    cam_closeup = make_camera("Cam_Closeup_Linkage", (195.0, 225.0, 182.0), (48.0, 6.0, 92.0), col_studio, lens=54.0)
    cam_rear_top = make_camera("Cam_Rear_Right_3Q", (-445.0, -420.0, 465.0), (-6.0, 0.0, 144.0), col_studio, lens=50.0)

    # Orthographic 4-view cameras with generous framing
    cam_left = make_camera("Cam_Ortho_Left", (-8.0, 950.0, 142.0), (-8.0, 0.0, 142.0), col_studio, ortho_scale_mm=430.0)
    cam_front = make_camera("Cam_Ortho_Front", (950.0, 0.0, 142.0), (0.0, 0.0, 142.0), col_studio, ortho_scale_mm=375.0)
    cam_top = make_camera("Cam_Ortho_Top", (-8.0, 0.0, 1150.0), (-8.0, 0.0, 100.0), col_studio, ortho_scale_mm=415.0)
    cam_iso = make_camera("Cam_Ortho_Iso", (620.0, 580.0, 520.0), (-8.0, 0.0, 140.0), col_studio, ortho_scale_mm=470.0)

    if MODE == "preview":
        configure_render_engine(samples=32, res_x=1120, res_y=760)
        render_view(cam_hero, "01_hero_3q.png", 1120, 760, 32)
        render_view(cam_closeup, "02_closeup_linkage.png", 1120, 760, 32)
        render_view(cam_rear_top, "03_rear_right_3q.png", 1120, 760, 32)
    else:
        configure_render_engine(samples=72, res_x=1440, res_y=960)
        render_view(cam_hero, "01_hero_3q.png", 1440, 960, 72)
        render_view(cam_closeup, "02_closeup_linkage.png", 1440, 960, 72)
        render_view(cam_rear_top, "03_rear_right_3q.png", 1440, 960, 72)
        render_view(cam_left, "v_left.png", 900, 640, 48)
        render_view(cam_top, "v_top.png", 900, 640, 48)
        render_view(cam_front, "v_front.png", 900, 640, 48)
        render_view(cam_iso, "v_iso.png", 900, 640, 48)
        compose_four_view_sheet()

    print("Blender build & render pipeline completed successfully!")


if __name__ == "__main__":
    main()

"""Parametric 3D CAD assembly for the 2026 NUEDC Problem H robot.

Exact hardware topology modeled from real competition hardware & WHEELTEC specs:
- WHEELTEC 3-wheel single-deck chassis: 320 x 240 mm, 66 mm drive-wheel height
- MG513XP28_12V geared rear drive motors + Ø65 mm rubber tires + front caster
- ZhangDaTou X42S V2.0B (NEMA 17 closed-loop stepper) + L-bracket (H_axis = 31 mm)
- 5 mm clamping flange coupler + 35.0 mm crank + 55.5 mm connecting rod
- 3D-printed front pipe end-cap (13.0 mm pin-to-pipe offset)
- 250 mm split 4-fen PPR pipe (OD 20 mm, ID 14.4 mm) + green trough + ruler
- Ø10 mm chrome steel ball resting at pipe center (0 cm)
- Rear stainless pivot post + butt hinge supporting rear end of pipe
- Center electronics stack: carrier PCB, LCSC Tianmengxing MSPM0G3507, 0.96" OLED,
  motor driver, DC-DC buck module, 12V LiPo battery, 5V power bank
- Overhead dual-K230 camera gantry (left white riser + right stainless mast +
  crossbar + two downward-facing 01Studio CanMV K230 boards with top LCDs)

All dimensions are in millimeters (mm). Ground plane is Z = 0.
+X = vehicle forward (front caster / stepper motor end)
-X = vehicle rear (two drive wheels / rear hinge pivot end)
+Y = vehicle left, -Y = vehicle right, +Z = upward
"""

import math
from build123d import (
    Align,
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Circle,
    Color,
    Compound,
    Cylinder,
    Line,
    Locations,
    Mode,
    Plane,
    Pos,
    Rectangle,
    RectangleRounded,
    Rot,
    SlotOverall,
    Sphere,
    extrude,
    make_face,
)

# ============================================================================
# 1. Parametric Engineering Dimensions (mm)
# ============================================================================
# Chassis (WHEELTEC 2026 3-wheel single-deck car)
CHASSIS_L = 320.0          # X: -160 .. +160
CHASSIS_W = 240.0          # Y: -120 .. +120
DECK_T = 3.0
WHEEL_D = 65.0
WHEEL_R = WHEEL_D / 2.0    # 32.5 mm
WHEEL_W = 27.0
WHEEL_X = -105.0
WHEEL_Y = 104.0            # Wheel inner face clears deck cutout cleanly
LOWER_DECK_Z0 = 38.0       # Bottom of single chassis deck plate
LOWER_DECK_Z1 = LOWER_DECK_Z0 + DECK_T   # 41.0 mm
UPPER_DECK_Z1 = LOWER_DECK_Z1            # Single deck mounting plane = 41.0 mm

# Front swivel caster
CASTER_X = 126.0
CASTER_WHEEL_D = 28.0
CASTER_WHEEL_R = CASTER_WHEEL_D / 2.0

# Exact WHEELTEC Four-Bar Crank-Rocker Linkage
H_MOTOR_AXIS = 31.0        # Deck top -> 42 stepper shaft axis
L1_CRANK = 35.0            # Crank pin-to-pin length
L2_ROD = 55.5              # Connecting rod pin-to-pin length
H_CAP_OFFSET = 13.0        # End-cap hinge pin -> pipe centerline
BEAM_LENGTH = 250.0        # 25 cm 4-fen PPR pipe

# Longitudinal placement of the 250 mm beam along the chassis centerline
X_PIVOT = -138.0           # Rear stainless hinge pivot axis
X_CAP_PIN = X_PIVOT + BEAM_LENGTH  # +112.0 mm (front end-cap pin)

# Stepper motor placement (shaft along -Y, crank-rod in X-Z plane near Y = -18)
X_MOTOR = 86.0
Z_MOTOR = UPPER_DECK_Z1 + H_MOTOR_AXIS  # 72.0 mm
CRANK_NEUTRAL_DEG = -20.0  # Real neutral crank orientation (matches real photos)

# Solve exact 4-bar linkage closure at neutral (horizontal beam)
_phi0 = math.radians(CRANK_NEUTRAL_DEG)
X_CRANK_PIN = X_MOTOR + L1_CRANK * math.cos(_phi0)
Z_CRANK_PIN = Z_MOTOR + L1_CRANK * math.sin(_phi0)
_dx_rod = X_CAP_PIN - X_CRANK_PIN
assert abs(_dx_rod) < L2_ROD, "Four-bar linkage cannot close!"
_dz_rod = math.sqrt(L2_ROD * L2_ROD - _dx_rod * _dx_rod)
Z_CAP_PIN = Z_CRANK_PIN + _dz_rod
ROD_ANGLE_DEG = math.degrees(math.atan2(_dz_rod, _dx_rod))

# Pipe geometry (standard 4-fen PPR: OD 20 mm, ID 14.4 mm)
PIPE_OD = 20.0
PIPE_OR = PIPE_OD / 2.0    # 10.0 mm
PIPE_ID = 14.4
PIPE_IR = PIPE_ID / 2.0    # 7.2 mm
Z_PIPE_CENTER = Z_CAP_PIN + H_CAP_OFFSET  # ~128.1 mm
BALL_D = 10.0
BALL_R = BALL_D / 2.0      # 5.0 mm
BALL_X = (X_PIVOT + X_CAP_PIN) / 2.0      # Pipe center (0 cm)
# Ball tangent to inner cylindrical trough bottom (Z_PIPE_CENTER - PIPE_IR)
BALL_Z = Z_PIPE_CENTER - PIPE_IR + BALL_R

# Verify linkage kinematic ratio around neutral (-8 deg to +12 deg motor travel)
def _solve_cap_z(motor_deg):
    rad = math.radians(CRANK_NEUTRAL_DEG + motor_deg)
    xc = X_MOTOR + L1_CRANK * math.cos(rad)
    zc = Z_MOTOR + L1_CRANK * math.sin(rad)
    dx = X_CAP_PIN - xc
    return zc + math.sqrt(L2_ROD * L2_ROD - dx * dx)

_beam_deg_min = math.degrees(math.asin((_solve_cap_z(-8.0) - Z_CAP_PIN) / BEAM_LENGTH))
_beam_deg_max = math.degrees(math.asin((_solve_cap_z(12.0) - Z_CAP_PIN) / BEAM_LENGTH))
assert -1.5 < _beam_deg_min < -0.5 and 1.0 < _beam_deg_max < 2.2, (
    f"Unexpected beam tilt range: {_beam_deg_min:.2f} .. {_beam_deg_max:.2f} deg"
)

# Linkage Y-planes (all flush contact, zero overlap)
MOTOR_BODY = 42.3
MOTOR_LEN = 48.0
MOTOR_FRONT_Y = -4.0       # Front mounting face of NEMA 17 body (body in Y: -4..+44.3)
BRACKET_T = 4.0            # L-bracket vertical plate sits at Y: -8..-4
COUPLER_LEN = 18.0         # Silver clamping flange sits at Y: -26..-8
LINK_T = 5.0               # 5 mm black acrylic crank & rod
CRANK_Y0 = -31.0           # Crank sits flush against coupler face (-31..-26)
ROD_Y0 = -36.0             # Connecting rod sits flush outside crank (-36..-31)

# Overhead dual-K230 gantry heights (centered directly above pipe 0 cm mark!)
GANTRY_X = -13.0
MAST_LEFT_Y = 98.0
MAST_RIGHT_Y = -98.0
GANTRY_TOP_Z = 270.0       # ~142 mm above pipe centerline for full 25 cm FOV

# Colors
C_CHASSIS = Color(0.11, 0.12, 0.14)
C_RUBBER = Color(0.16, 0.16, 0.17)
C_WHEEL_HUB = Color(0.28, 0.29, 0.32)
C_ALUMINUM = Color(0.76, 0.78, 0.81)
C_STEEL = Color(0.84, 0.86, 0.89)
C_BRASS = Color(0.78, 0.64, 0.26)
C_MOTOR_BODY = Color(0.18, 0.19, 0.21)
C_ACRYLIC_BLK = Color(0.08, 0.08, 0.09)
C_WHITE_3DP = Color(0.94, 0.94, 0.92)
C_PPR_WHITE = Color(0.95, 0.96, 0.96)
C_TROUGH_GREEN = Color(0.12, 0.62, 0.26)
C_RULER = Color(0.96, 0.95, 0.90)
C_CHROME = Color(0.90, 0.92, 0.95)
C_PCB_BLUE = Color(0.08, 0.30, 0.58)
C_PCB_GREEN = Color(0.10, 0.48, 0.24)
C_PCB_RED = Color(0.72, 0.14, 0.14)
C_PCB_WHITE = Color(0.94, 0.95, 0.97)
C_OLED = Color(0.05, 0.07, 0.10)
C_BATTERY = Color(0.12, 0.42, 0.82)
C_POWERBANK = Color(0.88, 0.89, 0.91)
C_SCREEN = Color(0.09, 0.14, 0.20)
C_LENS = Color(0.06, 0.06, 0.07)


def tag(shape, label, color):
    shape.label = label
    shape.color = color
    return shape


def make_deck_plate(z0, label):
    """Build WHEELTEC 320x240x3 mm deck plate with rear wheel-well cutouts & cable slots."""
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(z0)):
            RectangleRounded(CHASSIS_L, CHASSIS_W, radius=18.0)
            # Rear wheel-well cutouts (clear 65x27 mm wheels cleanly)
            with Locations((WHEEL_X, WHEEL_Y), (WHEEL_X, -WHEEL_Y)):
                Rectangle(78.0, 38.0, mode=Mode.SUBTRACT)
            # Center weight-relief / cable routing slots
            with Locations((-35.0, 0.0), (15.0, 0.0), (55.0, 0.0)):
                SlotOverall(48.0, 10.0, rotation=90.0, mode=Mode.SUBTRACT)
        extrude(amount=DECK_T)
    return tag(bp.part, label, C_CHASSIS)


def make_link_bar(length, r_end, thickness, label, color):
    """Build a 2D rounded link bar along +X (centered on pin 0 at X=0, pin 1 at X=length) extruded in +Y."""
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ):
            with Locations((length / 2.0, 0.0)):
                SlotOverall(length + 2.0 * r_end, 2.0 * r_end)
            with Locations((0.0, 0.0), (length, 0.0)):
                Circle(1.6, mode=Mode.SUBTRACT)
        extrude(amount=thickness)
    return tag(bp.part, label, color)


def make_crank_arm(label):
    """Build tapered 5 mm acrylic crank arm (hub Ø26 mm at origin -> M3 pin at X=L1_CRANK)."""
    r_hub = 13.0
    r_tip = 6.5
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ):
            Circle(r_hub)
            with Locations((L1_CRANK, 0.0)):
                Circle(r_tip)
            with BuildLine():
                Line((0.0, r_hub), (L1_CRANK, r_tip))
                Line((L1_CRANK, r_tip), (L1_CRANK, -r_tip))
                Line((L1_CRANK, -r_tip), (0.0, -r_hub))
                Line((0.0, -r_hub), (0.0, r_hub))
            make_face()
            with Locations((0.0, 0.0)):
                Circle(2.6, mode=Mode.SUBTRACT)
            with Locations((L1_CRANK, 0.0)):
                Circle(1.6, mode=Mode.SUBTRACT)
        extrude(amount=LINK_T)
    return tag(bp.part, label, C_ACRYLIC_BLK)


def build_assembly():
    parts = []

    # ------------------------------------------------------------------
    # 1. Single-Deck Chassis + Drive Wheels + Caster + Grayscale Sensor
    # ------------------------------------------------------------------
    parts.append(make_deck_plate(LOWER_DECK_Z0, "chassis_main_deck"))

    # Rear drive motors (MG513XP28_12V eccentric-shaft gearmotor) + rubber drive wheels
    for side, sign in [("left", 1.0), ("right", -1.0)]:
        # Eccentric shaft (+7 mm above motor can center): motor OD 25 mm sits flush under Z=38
        motor_z = WHEEL_R - 7.0  # 25.5 mm, top = 38.0 mm flush with lower deck
        motor_can = (
            Pos(WHEEL_X, sign * 50.0, motor_z)
            * Rot(90.0, 0.0, 0.0)
            * Cylinder(radius=12.5, height=48.0)
        )
        parts.append(tag(motor_can, f"drive_motor_{side}", C_MOTOR_BODY))

        # Gearbox housing spanning Y: 74..86, flush with motor can (74) and lower deck (38)
        gb = Pos(WHEEL_X, sign * 80.0, 18.0) * Box(
            24.0, 12.0, LOWER_DECK_Z0 - 18.0,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        parts.append(tag(gb, f"gearbox_mount_{side}", C_ALUMINUM))

        # Axle shaft flush between gearbox (86.0) and wheel inner face (90.5)
        axle = (
            Pos(WHEEL_X, sign * 88.25, WHEEL_R)
            * Rot(90.0, 0.0, 0.0)
            * Cylinder(radius=3.0, height=4.5)
        )
        parts.append(tag(axle, f"drive_axle_{side}", C_STEEL))

        # Rubber tire (Ø65 x 27 mm, Y: 90.5..117.5, bottom touches Z=0)
        wheel = (
            Pos(WHEEL_X, sign * WHEEL_Y, WHEEL_R)
            * Rot(90.0, 0.0, 0.0)
            * Cylinder(radius=WHEEL_R, height=WHEEL_W)
        )
        parts.append(tag(wheel, f"drive_wheel_{side}", C_RUBBER))

    # Front swivel caster assembly (proper U-fork clearing wheel cleanly, touching Z=0 & Z=38)
    caster_plate = Pos(CASTER_X, 0.0, LOWER_DECK_Z0 - 4.0) * Cylinder(
        radius=14.0, height=4.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    caster_yoke = Pos(CASTER_X, 0.0, CASTER_WHEEL_D + 1.0) * Box(
        14.0, 18.0, (LOWER_DECK_Z0 - 4.0) - (CASTER_WHEEL_D + 1.0),
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    caster_leg_l = Pos(CASTER_X, 7.5, CASTER_WHEEL_R - 2.0) * Box(
        10.0, 3.0, (CASTER_WHEEL_D + 1.0) - (CASTER_WHEEL_R - 2.0),
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    caster_leg_r = Pos(CASTER_X, -7.5, CASTER_WHEEL_R - 2.0) * Box(
        10.0, 3.0, (CASTER_WHEEL_D + 1.0) - (CASTER_WHEEL_R - 2.0),
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    caster_wheel = (
        Pos(CASTER_X, 0.0, CASTER_WHEEL_R)
        * Rot(90.0, 0.0, 0.0)
        * Cylinder(radius=CASTER_WHEEL_R, height=12.0)
    )
    parts.append(tag(caster_plate, "front_caster_base", C_STEEL))
    parts.append(tag(caster_yoke, "front_caster_yoke", C_STEEL))
    parts.append(tag(caster_leg_l, "front_caster_leg_l", C_STEEL))
    parts.append(tag(caster_leg_r, "front_caster_leg_r", C_STEEL))
    parts.append(tag(caster_wheel, "front_caster_wheel", C_RUBBER))

    # 8-channel grayscale line sensor bar mounted under front chassis
    gray_standoff_l = Pos(85.0, 42.0, 16.0) * Cylinder(
        radius=2.5, height=LOWER_DECK_Z0 - 16.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    gray_standoff_r = Pos(85.0, -42.0, 16.0) * Cylinder(
        radius=2.5, height=LOWER_DECK_Z0 - 16.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    gray_bar = Pos(85.0, 0.0, 12.0) * Box(
        18.0, 110.0, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    parts.append(tag(gray_standoff_l, "gray_sensor_post_l", C_BRASS))
    parts.append(tag(gray_standoff_r, "gray_sensor_post_r", C_BRASS))
    parts.append(tag(gray_bar, "grayscale_8ch_sensor", C_PCB_BLUE))

    # ------------------------------------------------------------------
    # 2. Front Drive End: L-Bracket + ZhangDaTou X42S V2.0B + Four-Bar Linkage
    # ------------------------------------------------------------------
    # Aluminum L-bracket for NEMA 17 stepper (H_axis = 31 mm above upper deck)
    bracket_base = Pos(X_MOTOR, 14.0, UPPER_DECK_Z1) * Box(
        52.0, 44.0, BRACKET_T, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    # Vertical face sits flush in front of motor at Y: -8..-4, Z: 80..130
    with BuildPart() as bp_bv:
        with BuildSketch(Plane.XZ.offset(-MOTOR_FRONT_Y)):
            with Locations((X_MOTOR, UPPER_DECK_Z1 + BRACKET_T + 25.0)):
                Rectangle(52.0, 50.0)
            with Locations((X_MOTOR, Z_MOTOR)):
                Circle(11.5, mode=Mode.SUBTRACT)
        extrude(amount=BRACKET_T)
    bracket_vert = tag(bp_bv.part, "stepper_bracket_face", C_ACRYLIC_BLK)
    parts.append(tag(bracket_base, "stepper_bracket_base", C_ACRYLIC_BLK))
    parts.append(bracket_vert)

    # ZhangDaTou X42S V2.0B NEMA 17 closed-loop stepper motor (flush at Y=-4..+44.3)
    motor_z0 = Z_MOTOR - MOTOR_BODY / 2.0  # 107 - 21.15 = 85.85 mm (clears bracket base top 80.0 mm)
    stepper_body = Pos(X_MOTOR, MOTOR_FRONT_Y + MOTOR_LEN / 2.0, Z_MOTOR) * Box(
        MOTOR_BODY, MOTOR_LEN, MOTOR_BODY
    )
    # Rear encoder / Emm_V5 driver cap + top XH communication header
    encoder_cap = Pos(X_MOTOR, MOTOR_FRONT_Y + MOTOR_LEN + 7.0, Z_MOTOR) * Box(
        40.0, 14.0, 40.0
    )
    comm_header = Pos(X_MOTOR, MOTOR_FRONT_Y + MOTOR_LEN + 7.0, Z_MOTOR + 20.0) * Box(
        22.0, 10.0, 8.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    # Output shaft (Ø5 mm protruding from Y=-4 to Y=-26 through bracket bore & coupler bore)
    motor_shaft = (
        Pos(X_MOTOR, MOTOR_FRONT_Y - 11.0, Z_MOTOR)
        * Rot(90.0, 0.0, 0.0)
        * Cylinder(radius=2.5, height=22.0)
    )
    parts.append(tag(stepper_body, "stepper_x42s_body", C_MOTOR_BODY))
    parts.append(tag(encoder_cap, "stepper_x42s_encoder_cap", C_ACRYLIC_BLK))
    parts.append(tag(comm_header, "stepper_x42s_uart_header", C_WHITE_3DP))
    parts.append(tag(motor_shaft, "stepper_x42s_shaft", C_STEEL))

    # 5 mm clamping flange coupler (Ø26 x 18 mm, Y: -26..-8, with Ø5.1 mm central bore)
    with BuildPart() as bp_coupler:
        with Locations(Pos(X_MOTOR, MOTOR_FRONT_Y - BRACKET_T - COUPLER_LEN / 2.0, Z_MOTOR) * Rot(90.0, 0.0, 0.0)):
            Cylinder(radius=13.0, height=COUPLER_LEN)
            Cylinder(radius=2.55, height=COUPLER_LEN + 1.0, mode=Mode.SUBTRACT)
    parts.append(tag(bp_coupler.part, "flange_coupler_5mm", C_ALUMINUM))

    # Active crank arm (L1 = 35.0 mm, rotated by CRANK_NEUTRAL_DEG in X-Z, Y: -31..-26)
    crank = (
        Pos(X_MOTOR, CRANK_Y0 + LINK_T, Z_MOTOR)
        * Rot(0.0, -CRANK_NEUTRAL_DEG, 0.0)
        * make_crank_arm("crank_arm_35mm")
    )
    parts.append(tag(crank, "crank_arm_35mm", C_ACRYLIC_BLK))

    # M3 hinge screw (shaft + button head seated flush against connecting rod at Y=-36)
    with BuildPart() as bp_pin1:
        with Locations(Pos(X_CRANK_PIN, CRANK_Y0, Z_CRANK_PIN) * Rot(90.0, 0.0, 0.0)):
            Cylinder(radius=1.55, height=10.0)
        with Locations(Pos(X_CRANK_PIN, ROD_Y0 - 0.8, Z_CRANK_PIN) * Rot(90.0, 0.0, 0.0)):
            Cylinder(radius=2.8, height=1.6)
    parts.append(tag(bp_pin1.part, "linkage_pin_crank", C_STEEL))

    # Connecting rod (L2 = 55.5 mm, Y: -36..-31)
    rod = (
        Pos(X_CRANK_PIN, ROD_Y0 + LINK_T, Z_CRANK_PIN)
        * Rot(0.0, -ROD_ANGLE_DEG, 0.0)
        * make_link_bar(L2_ROD, 6.0, LINK_T, "connecting_rod_55_5mm", C_ACRYLIC_BLK)
    )
    parts.append(tag(rod, "connecting_rod_55_5mm", C_ACRYLIC_BLK))

    # Upper M3 hinge screw spanning rod (-36..-31) into end-cap lug (-31..-14), head flush at Y=-36
    with BuildPart() as bp_pin2:
        with Locations(Pos(X_CAP_PIN, -25.5, Z_CAP_PIN) * Rot(90.0, 0.0, 0.0)):
            Cylinder(radius=1.55, height=21.0)
        with Locations(Pos(X_CAP_PIN, ROD_Y0 - 0.8, Z_CAP_PIN) * Rot(90.0, 0.0, 0.0)):
            Cylinder(radius=2.8, height=1.6)
    parts.append(tag(bp_pin2.part, "linkage_pin_cap", C_STEEL))

    # ------------------------------------------------------------------
    # 3. White 3D-Printed End-Cap + 250 mm Split PPR Pipe + Green Trough + Ball
    # ------------------------------------------------------------------
    # White 3D-printed front pipe end-cap sleeve + side hinge lug
    # Sleeve surrounds pipe front end (X: 100..120, Y: -14..+14, Z: Z_PIPE_CENTER-13..Z_PIPE_CENTER+13)
    # Plus side lug extending down/outward to embrace pin_upper at (X_CAP_PIN=112, Y=-31..-14, Z=Z_CAP_PIN)
    cap_sleeve = Pos(X_CAP_PIN, 0.0, Z_PIPE_CENTER) * Box(20.0, 28.0, 26.0)
    cap_lug = Pos(X_CAP_PIN, -22.0, (Z_CAP_PIN + Z_PIPE_CENTER) / 2.0 - 2.0) * Box(
        14.0, 18.0, (Z_PIPE_CENTER - Z_CAP_PIN) + 12.0
    )
    with BuildPart() as bp_cap:
        bp_cap.part = cap_sleeve + cap_lug
        # Bore inner socket for pipe on -X side (X: 101..115)
        with Locations(Pos(X_CAP_PIN - 4.0, 0.0, Z_PIPE_CENTER) * Rot(0.0, 90.0, 0.0)):
            Cylinder(radius=PIPE_OR + 0.08, height=16.0, mode=Mode.SUBTRACT)
        # Open top trough window on sleeve
        with Locations(Pos(X_CAP_PIN - 4.0, 0.0, Z_PIPE_CENTER + 6.5)):
            Box(16.0, PIPE_OD + 0.16, 13.0, mode=Mode.SUBTRACT)
        # M3 pin bore (clears pin_upper R=1.55 mm)
        with Locations(Pos(X_CAP_PIN, -22.5, Z_CAP_PIN) * Rot(90.0, 0.0, 0.0)):
            Cylinder(radius=1.62, height=20.0, mode=Mode.SUBTRACT)
    parts.append(tag(bp_cap.part, "front_3dp_pipe_endcap", C_WHITE_3DP))

    # 250 mm split 4-fen PPR pipe (U-trough from X_PIVOT=-138 to X_CAP_PIN=+112)
    liner_t = 0.6
    with BuildPart() as bp_pipe_outer:
        with BuildSketch(Plane.YZ.offset(X_PIVOT)):
            with Locations((0.0, Z_PIPE_CENTER)):
                Circle(PIPE_OR)
                Circle(PIPE_IR + liner_t, mode=Mode.SUBTRACT)
                with Locations((0.0, PIPE_OR)):
                    Rectangle(PIPE_OD + 2.0, PIPE_OD - 3.0, mode=Mode.SUBTRACT)
        extrude(amount=BEAM_LENGTH)
    parts.append(tag(bp_pipe_outer.part, "ppr_pipe_250mm_white", C_PPR_WHITE))

    with BuildPart() as bp_liner:
        with BuildSketch(Plane.YZ.offset(X_PIVOT)):
            with Locations((0.0, Z_PIPE_CENTER)):
                Circle(PIPE_IR + liner_t)
                Circle(PIPE_IR, mode=Mode.SUBTRACT)
                with Locations((0.0, PIPE_OR)):
                    Rectangle(PIPE_OD + 2.0, PIPE_OD - 3.0, mode=Mode.SUBTRACT)
        extrude(amount=BEAM_LENGTH)
    parts.append(tag(bp_liner.part, "ppr_green_contrast_trough", C_TROUGH_GREEN))

    # Centimeter scale ruler strip seated flush on top of the +Y rim (Z = Z_PIPE_CENTER + 1.5)
    ruler = Pos(-13.0, 13.0, Z_PIPE_CENTER + 1.5) * Box(
        224.0, 10.0, 1.2, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    parts.append(tag(ruler, "beam_cm_scale_ruler", C_RULER))

    # Ø10 mm chrome steel ball resting at 0 cm (exact tangent contact with inner trough)
    ball = Pos(BALL_X, 0.0, BALL_Z) * Sphere(radius=BALL_R)
    parts.append(tag(ball, "steel_ball_10mm", C_CHROME))

    # ------------------------------------------------------------------
    # 4. Rear Pivot Post + Stainless Butt Hinge (at X_PIVOT = -138 mm)
    # ------------------------------------------------------------------
    hinge_z_bottom = Z_PIPE_CENTER - PIPE_OR - 4.0
    pivot_flange = Pos(X_PIVOT, 0.0, UPPER_DECK_Z1) * Cylinder(
        radius=15.0, height=5.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    pivot_post = Pos(X_PIVOT, 0.0, UPPER_DECK_Z1 + 5.0) * Cylinder(
        radius=5.0,
        height=hinge_z_bottom - (UPPER_DECK_Z1 + 5.0),
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    # Stainless butt hinge: lower leaf + tangent knuckle + upper leaf supporting pipe bottom
    hinge_lower = Pos(X_PIVOT + 11.0, 0.0, hinge_z_bottom) * Box(
        22.0, 34.0, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    hinge_upper = Pos(X_PIVOT + 11.0, 0.0, Z_PIPE_CENTER - PIPE_OR - 2.0) * Box(
        22.0, 34.0, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    hinge_knuckle = (
        Pos(X_PIVOT - 2.0, 0.0, hinge_z_bottom + 2.0)
        * Rot(90.0, 0.0, 0.0)
        * Cylinder(radius=2.0, height=34.0)
    )
    parts.append(tag(pivot_flange, "rear_pivot_flange", C_STEEL))
    parts.append(tag(pivot_post, "rear_pivot_post", C_STEEL))
    parts.append(tag(hinge_lower, "rear_hinge_base", C_STEEL))
    parts.append(tag(hinge_knuckle, "rear_hinge_pin", C_ALUMINUM))
    parts.append(tag(hinge_upper, "rear_hinge_cradle", C_STEEL))

    # ------------------------------------------------------------------
    # 5. On-Deck Electronics (Tianmengxing MSPM0G3507 + Carrier + OLED + Battery)
    # ------------------------------------------------------------------
    # Carrier PCB on 8 mm brass standoffs (Z=84..85.6)
    pcb_x, pcb_y = -18.0, 4.0
    pcb_l, pcb_w = 96.0, 74.0
    for idx, (dx, dy) in enumerate([(-42, -31), (42, -31), (-42, 31), (42, 31)]):
        st = Pos(pcb_x + dx, pcb_y + dy, UPPER_DECK_Z1) * Cylinder(
            radius=2.5, height=8.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        parts.append(tag(st, f"pcb_standoff_{idx+1}", C_BRASS))
    carrier_pcb = Pos(pcb_x, pcb_y, UPPER_DECK_Z1 + 8.0) * Box(
        pcb_l, pcb_w, 1.6, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    parts.append(tag(carrier_pcb, "mspm0_carrier_pcb", C_PCB_BLUE))

    # LCSC Tianmengxing MSPM0G3507 board plugged via 6 mm headers on carrier
    hdr_l = Pos(pcb_x - 4.0, pcb_y + 14.0, UPPER_DECK_Z1 + 9.6) * Box(
        52.0, 2.5, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    hdr_r = Pos(pcb_x - 4.0, pcb_y - 14.0, UPPER_DECK_Z1 + 9.6) * Box(
        52.0, 2.5, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    mspm0_board = Pos(pcb_x - 4.0, pcb_y, UPPER_DECK_Z1 + 15.6) * Box(
        62.0, 34.0, 1.6, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    parts.append(tag(hdr_l, "mspm0_header_l", C_ACRYLIC_BLK))
    parts.append(tag(hdr_r, "mspm0_header_r", C_ACRYLIC_BLK))
    parts.append(tag(mspm0_board, "lcsc_mspm0g3507_board", C_PCB_WHITE))

    # 0.96" I2C OLED display mounted on left side of carrier PCB (clear of mspm0_header_l)
    oled_pcb = Pos(pcb_x - 34.0, pcb_y + 26.0, UPPER_DECK_Z1 + 9.6) * Box(
        22.0, 20.0, 1.6, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    oled_screen = Pos(pcb_x - 34.0, pcb_y + 26.0, UPPER_DECK_Z1 + 11.2) * Box(
        18.0, 14.0, 1.8, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    parts.append(tag(oled_pcb, "oled_096_pcb", C_PCB_BLUE))
    parts.append(tag(oled_screen, "oled_096_screen", C_OLED))

    # Red motor driver board on carrier PCB front-right (clear of mspm0_header_r)
    driver_pcb = Pos(pcb_x + 33.0, pcb_y - 25.0, UPPER_DECK_Z1 + 9.6) * Box(
        20.0, 18.0, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    parts.append(tag(driver_pcb, "dc_motor_driver_mod", C_PCB_RED))

    # Green DC-DC 5V buck converter module (front-right deck, clear of mast & stepper)
    buck_pcb = Pos(40.0, -72.0, UPPER_DECK_Z1) * Box(
        44.0, 32.0, 12.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    parts.append(tag(buck_pcb, "dcdc_buck_5v_module", C_PCB_GREEN))

    # Blue 12V LiPo battery pack (rear-right deck, clear of right drive wheel Y <= -90.5)
    lipo_pack = Pos(-102.0, -56.0, UPPER_DECK_Z1) * Box(
        68.0, 42.0, 20.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    parts.append(tag(lipo_pack, "battery_12v_lipo", C_BATTERY))

    # White independent 5V power bank for dual K230 boards (front-left deck, clear of mast & stepper)
    powerbank = Pos(38.0, 80.0, UPPER_DECK_Z1) * Box(
        60.0, 40.0, 18.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    parts.append(tag(powerbank, "k230_5v_powerbank", C_POWERBANK))

    # ------------------------------------------------------------------
    # 6. Overhead Dual-K230 Camera Gantry (matches real competition video!)
    # ------------------------------------------------------------------
    # Left white PVC/PPR riser column (X=28, Y=+92)
    mast_l_base = Pos(GANTRY_X, MAST_LEFT_Y, UPPER_DECK_Z1) * Cylinder(
        radius=16.0, height=6.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    mast_l_tube = Pos(GANTRY_X, MAST_LEFT_Y, UPPER_DECK_Z1 + 6.0) * Cylinder(
        radius=10.0,
        height=GANTRY_TOP_Z - (UPPER_DECK_Z1 + 6.0),
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    parts.append(tag(mast_l_base, "gantry_left_flange", C_WHITE_3DP))
    parts.append(tag(mast_l_tube, "gantry_left_ppr_mast", C_PPR_WHITE))

    # Right stainless steel mast (X=28, Y=-92)
    mast_r_base = Pos(GANTRY_X, MAST_RIGHT_Y, UPPER_DECK_Z1) * Cylinder(
        radius=15.0, height=5.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    mast_r_rod = Pos(GANTRY_X, MAST_RIGHT_Y, UPPER_DECK_Z1 + 5.0) * Cylinder(
        radius=4.5,
        height=GANTRY_TOP_Z - (UPPER_DECK_Z1 + 5.0),
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    parts.append(tag(mast_r_base, "gantry_right_flange", C_STEEL))
    parts.append(tag(mast_r_rod, "gantry_right_steel_mast", C_STEEL))

    # Horizontal overhead crossbar bridging both masts at Z = GANTRY_TOP_Z..GANTRY_TOP_Z+4
    crossbar = Pos(GANTRY_X, 0.0, GANTRY_TOP_Z) * Box(
        24.0, (MAST_LEFT_Y - MAST_RIGHT_Y) + 28.0, 4.0,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    )
    parts.append(tag(crossbar, "gantry_top_crossbar", C_ACRYLIC_BLK))

    # Two side-by-side 01Studio CanMV K230 boards mounted on overhead crossbar
    # Board 1 (Y = -36 mm): Main vision & ball-beam control K230
    # Board 2 (Y = +36 mm): Independent wireless RTSP video K230
    for name, ky in [("k230_vision_ctrl", -36.0), ("k230_wireless_rtsp", 36.0)]:
        # Camera mount plate & PCB sitting on top of crossbar (Z = GANTRY_TOP_Z + 4)
        k_body = Pos(GANTRY_X, ky, GANTRY_TOP_Z + 4.0) * Box(
            84.0, 62.0, 8.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        # Top LCD display (facing upward for easy live debugging, as in real video)
        k_lcd = Pos(GANTRY_X, ky, GANTRY_TOP_Z + 12.0) * Box(
            74.0, 52.0, 2.5, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        # Downward-facing camera lens protruding below crossbar toward the 25 cm pipe
        k_lens = Pos(GANTRY_X, ky, GANTRY_TOP_Z - 14.0) * Cylinder(
            radius=8.5, height=14.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        parts.append(tag(k_body, f"{name}_body", C_ACRYLIC_BLK))
        parts.append(tag(k_lcd, f"{name}_lcd", C_SCREEN))
        parts.append(tag(k_lens, f"{name}_lens", C_LENS))

    return Compound(label="NUEDC_2026_ProblemH_Vehicle", children=parts)


if __name__ == "__main__":
    from pathlib import Path
    import sys
    from build123d import export_step

    out_path = (
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else Path(__file__).resolve().parent / "26h_vehicle_assembly.step"
    )
    assembly = build_assembly()
    export_step(assembly, str(out_path))
    print(f"Exported STEP: {out_path} ({out_path.stat().st_size} bytes)")

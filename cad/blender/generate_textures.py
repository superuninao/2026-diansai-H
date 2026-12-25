"""Generate crisp procedural PNG textures for the 26H Blender remodel.

Produces high-resolution PBR/emissive/bump textures matching the real
2026 NUEDC Problem H competition robot photos:
- Centimeter ruler strip glued along the split PPR pipe
- LCSC Tianmengxing MSPM0G3507 white dev board silkscreen
- WHEELTEC blue carrier PCB texture
- 0.96" dual-color yellow/cyan OLED telemetry display
- ZhangDaTou X42S rear closed-loop micro-OLED ("0.0° / 0.00err / 0clk")
- Dual 01Studio CanMV K230 live overhead camera LCD screens
- 12V blue LiPo battery spec sticker
- WHEELTEC 65mm rubber tire labyrinth tread bump map
- Round "QC PASS 03" sticker for the transparent side module
"""

import math
import os
from PIL import Image, ImageDraw, ImageFont

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "textures")
os.makedirs(OUT_DIR, exist_ok=True)


def load_font(size: int, bold: bool = False):
    candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf",
    ]
    for path in candidates:
        if os.path.exists(path):
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def make_ruler_texture():
    """250 mm ruler: 12..0..12 cm with millimeter ticks."""
    w, h = 2500, 220
    img = Image.new("RGB", (w, h), (245, 244, 238))
    d = ImageDraw.Draw(img)

    # Subtle paper edge border
    d.rectangle([0, 0, w - 1, h - 1], outline=(210, 208, 200), width=3)

    font_big = load_font(44, bold=True)
    font_small = load_font(24, bold=False)

    # 250 mm -> 10 px per mm, centered at 1250 px (0 cm)
    for mm in range(-122, 123):
        x = int(w // 2 + mm * 10)
        if mm % 10 == 0:
            tick_h = 92
            lw = 5 if mm == 0 else 4
            color = (180, 25, 25) if mm == 0 else (24, 24, 28)
        elif mm % 5 == 0:
            tick_h = 64
            lw = 3
            color = (36, 36, 40)
        else:
            tick_h = 38
            lw = 2
            color = (60, 60, 66)
        d.line([(x, h - 8), (x, h - 8 - tick_h)], fill=color, width=lw)

        if mm % 10 == 0:
            cm = abs(mm // 10)
            label = str(cm)
            bbox = d.textbbox((0, 0), label, font=font_big)
            tw = bbox[2] - bbox[0]
            txt_color = (190, 24, 24) if mm == 0 else (24, 24, 28)
            d.text((x - tw // 2, 26), label, fill=txt_color, font=font_big)

    d.text((28, 30), "cm", fill=(80, 80, 86), font=font_small)
    d.text((w - 80, 30), "cm", fill=(80, 80, 86), font=font_small)
    img.save(os.path.join(OUT_DIR, "ruler_cm.png"))


def make_mspm0_texture():
    """White LCSC Tianmengxing MSPM0G3507 dev board top silkscreen."""
    w, h = 1024, 512
    img = Image.new("RGB", (w, h), (242, 244, 248))
    d = ImageDraw.Draw(img)

    # Subtle matte white silkscreen border
    d.rectangle([10, 10, w - 11, h - 11], outline=(205, 212, 222), width=3)

    # Gold corner mounting holes
    for cx, cy in [(44, 44), (w - 44, 44), (44, h - 44), (w - 44, h - 44)]:
        d.ellipse([cx - 26, cy - 26, cx + 26, cy + 26], fill=(214, 175, 74))
        d.ellipse([cx - 13, cy - 13, cx + 13, cy + 13], fill=(40, 42, 46))

    # Top and bottom 20-pin gold header pad rows
    font_pin = load_font(15, bold=True)
    for row_y, label_y in [(48, 72), (h - 48, h - 94)]:
        for i in range(20):
            px = 135 + i * 39
            d.ellipse([px - 11, row_y - 11, px + 11, row_y + 11], fill=(216, 178, 76))
            d.ellipse([px - 5, row_y - 5, px + 5, row_y + 5], fill=(32, 34, 38))
            pin_lbl = f"P{'A' if row_y < 200 else 'B'}{i}"
            d.text((px - 12, label_y), pin_lbl, fill=(52, 62, 78), font=font_pin)

    # Signature LCSC cyan-blue silkscreen banners
    banner_blue = (18, 152, 218)
    d.rounded_rectangle([180, 118, 560, 162], radius=8, fill=banner_blue)
    d.rounded_rectangle([490, 348, 840, 392], radius=8, fill=banner_blue)

    font_banner = load_font(28, bold=True)
    font_sub = load_font(22, bold=True)
    d.text((208, 125), "MSPM0G3507  32-BIT", fill=(250, 252, 255), font=font_banner)
    d.text((525, 355), "LCSC  TIANMENGXING", fill=(250, 252, 255), font=font_sub)

    # Center LQFP-64 MCU chip
    cx, cy, r = 512, 256, 72
    # Silver gull-wing pins
    for k in range(-6, 7):
        off = k * 10
        d.rectangle([cx + off - 2, cy - r - 18, cx + off + 2, cy + r + 18], fill=(195, 200, 208))
        d.rectangle([cx - r - 18, cy + off - 2, cx + r + 18, cy + off + 2], fill=(195, 200, 208))
    d.rectangle([cx - r, cy - r, cx + r, cy + r], fill=(32, 35, 40), outline=(58, 62, 70), width=3)
    d.ellipse([cx - r + 12, cy - r + 12, cx - r + 24, cy - r + 24], fill=(110, 115, 122))
    font_ic = load_font(18, bold=True)
    d.text((cx - 48, cy - 22), "TI ARM", fill=(185, 192, 202), font=font_ic)
    d.text((cx - 56, cy + 4), "M0G3507", fill=(165, 174, 185), font=font_ic)

    # Decorative SMD traces & passive arrays
    for sx, sy in [(250, 220), (250, 255), (250, 290), (310, 220), (310, 255), (710, 210), (710, 255), (710, 300), (775, 230)]:
        d.rectangle([sx - 12, sy - 6, sx + 12, sy + 6], fill=(180, 150, 88))
        d.rectangle([sx - 6, sy - 6, sx + 6, sy + 6], fill=(46, 48, 54))

    # USB-C footprint on left edge
    d.rounded_rectangle([16, 206, 115, 306], radius=10, fill=(182, 188, 196), outline=(120, 126, 134), width=3)

    img.save(os.path.join(OUT_DIR, "mspm0_tianmengxing.png"))


def make_carrier_pcb_texture():
    """Deep royal-blue WHEELTEC carrier PCB with subtle traces and silkscreen."""
    w, h = 1024, 800
    img = Image.new("RGB", (w, h), (14, 68, 138))
    d = ImageDraw.Draw(img)

    # Lighter blue copper pour trace patterns
    trace_c = (22, 86, 166)
    for y in range(60, h - 60, 26):
        d.line([(50, y), (w - 50, y)], fill=trace_c, width=4)
    for x in range(80, w - 80, 48):
        d.line([(x, 60), (x, h - 60)], fill=trace_c, width=3)

    # Board outline silkscreen
    d.rounded_rectangle([14, 14, w - 15, h - 15], radius=24, outline=(228, 236, 246), width=4)

    # Silkscreen zones
    font_s = load_font(22, bold=True)
    font_xs = load_font(16, bold=True)
    d.rectangle([160, 150, 740, 560], outline=(220, 232, 245), width=3)
    d.text((180, 116), "MSPM0G3507 CARRIER  V2.1", fill=(235, 242, 250), font=font_s)

    # Header silkscreen grids
    for hx in [180, 310, 440, 680]:
        d.rectangle([hx, 610, hx + 95, 730], outline=(225, 235, 245), width=2)
        for ix in range(4):
            for iy in range(4):
                px = hx + 16 + ix * 21
                py = 628 + iy * 25
                d.ellipse([px - 6, py - 6, px + 6, py + 6], fill=(214, 178, 80))
                d.ellipse([px - 2, py - 2, px + 2, py + 2], fill=(16, 20, 26))

    d.text((185, 586), "UART2 K230", fill=(235, 242, 250), font=font_xs)
    d.text((318, 586), "I2C OLED", fill=(235, 242, 250), font=font_xs)
    d.text((445, 586), "GRAY 8CH", fill=(235, 242, 250), font=font_xs)
    d.text((685, 586), "MOTOR PWM", fill=(235, 242, 250), font=font_xs)

    # Corner mounting pads
    for cx, cy in [(46, 46), (w - 46, 46), (46, h - 46), (w - 46, h - 46)]:
        d.ellipse([cx - 22, cy - 22, cx + 22, cy + 22], fill=(214, 178, 80))
        d.ellipse([cx - 11, cy - 11, cx + 11, cy + 11], fill=(20, 22, 26))

    img.save(os.path.join(OUT_DIR, "carrier_pcb_blue.png"))


def make_oled_texture():
    """0.96 inch dual-color yellow/cyan OLED screen."""
    w, h = 512, 256
    img = Image.new("RGB", (w, h), (5, 8, 12))
    d = ImageDraw.Draw(img)

    yellow = (255, 212, 46)
    cyan = (46, 214, 255)
    f_top = load_font(34, bold=True)
    f_body = load_font(30, bold=True)

    d.text((18, 14), "26H  Q3:BAL  OK", fill=yellow, font=f_top)
    d.line([(10, 62), (w - 10, 62)], fill=(90, 76, 18), width=2)

    d.text((20, 80),  "POS:  +0.02 cm", fill=cyan, font=f_body)
    d.text((20, 126), "VEL:   0.00 cm/s", fill=cyan, font=f_body)
    d.text((20, 172), "ANG:  +0.00 deg", fill=cyan, font=f_body)
    d.text((20, 214), "STATE:1  PASS:1", fill=(86, 255, 195), font=load_font(26, bold=True))

    img.save(os.path.join(OUT_DIR, "oled_096.png"))


def make_x42s_oled_texture():
    """ZhangDaTou X42S rear closed-loop micro-OLED readout."""
    w, h = 512, 256
    img = Image.new("RGB", (w, h), (16, 18, 22))
    d = ImageDraw.Draw(img)

    # Dark screen frame
    d.rounded_rectangle([24, 24, w - 24, h - 24], radius=12, fill=(6, 10, 16), outline=(52, 56, 64), width=4)
    f = load_font(44, bold=True)
    glow = (175, 232, 255)
    d.text((64, 42), "0.0 deg", fill=glow, font=f)
    d.text((64, 104), "0.00err", fill=glow, font=f)
    d.text((64, 166), "0clk  EN", fill=(120, 240, 190), font=f)

    img.save(os.path.join(OUT_DIR, "x42s_oled.png"))


def make_k230_screen_texture(filename: str, mode: str):
    """Live overhead camera UI displayed on the upward-facing K230 3.5" LCDs."""
    w, h = 640, 960  # Portrait orientation matching the longitudinal side-by-side screens!
    img = Image.new("RGB", (w, h), (18, 24, 34))
    d = ImageDraw.Draw(img)

    # Background blurred chassis & blue PCB shapes seen from above
    d.rectangle([30, 60, w - 30, h - 60], fill=(22, 30, 44))
    d.rounded_rectangle([70, 240, 260, 700], radius=16, fill=(24, 78, 152))
    d.rounded_rectangle([380, 260, 565, 680], radius=16, fill=(26, 84, 160))
    # Yellow XT60 blob & blue battery blob on right
    d.rounded_rectangle([420, 520, 495, 580], radius=10, fill=(238, 178, 28))
    d.rounded_rectangle([410, 620, 575, 790], radius=14, fill=(32, 118, 212))
    # White MSPM0 hint on left
    d.rounded_rectangle([120, 320, 235, 560], radius=10, fill=(215, 224, 236))

    # Vertical green PPR trough running straight down the center!
    pipe_x = w // 2 - 18
    d.rectangle([pipe_x - 36, 48, pipe_x + 36, h - 48], fill=(228, 236, 234))
    d.rectangle([pipe_x - 24, 54, pipe_x + 24, h - 54], fill=(18, 176, 74))
    # Inner trough highlight gradient
    d.rectangle([pipe_x - 10, 54, pipe_x + 10, h - 54], fill=(38, 206, 98))

    # White paper ruler right beside the green pipe
    rx0 = pipe_x + 36
    d.rectangle([rx0, 52, rx0 + 38, h - 52], fill=(238, 240, 242))
    for ty in range(70, h - 70, 14):
        tl = 22 if (ty - h // 2) % 70 == 0 else 12
        d.line([(rx0, ty), (rx0 + tl, ty)], fill=(60, 66, 76), width=2)

    # Chrome steel ball near 0 cm center
    bx, by = pipe_x, h // 2 + (12 if mode == "vision" else -8)
    d.ellipse([bx - 16, by - 16, bx + 16, by + 16], fill=(195, 208, 222), outline=(120, 130, 142), width=2)
    d.ellipse([bx - 9, by - 10, bx - 1, by - 2], fill=(255, 255, 255))

    # Vision HUD overlays
    f_hud = load_font(26, bold=True)
    f_sm = load_font(20, bold=True)

    if mode == "vision":
        # ROI box + Hough circle + target crosshair
        d.rectangle([pipe_x - 44, 70, pipe_x + 44, h - 70], outline=(80, 235, 255), width=3)
        d.line([(36, by), (w - 36, by)], fill=(255, 255, 255), width=2)
        d.line([(bx, 70), (bx, h - 70)], fill=(255, 255, 255), width=2)
        d.ellipse([bx - 26, by - 26, bx + 26, by + 26], outline=(255, 76, 76), width=4)
        # Top telemetry bar
        d.rectangle([0, 0, w, 58], fill=(10, 16, 26))
        d.text((18, 14), "26H VISION   Q3 PASS", fill=(72, 255, 152), font=f_hud)
        d.rectangle([0, h - 58, w, h], fill=(10, 16, 26))
        d.text((18, h - 44), "X:+0.0cm  V:0.0  OUT:+0.0d", fill=(235, 245, 255), font=f_sm)
    else:
        # Wireless RTSP FPV streamer screen
        d.rectangle([0, 0, w, 58], fill=(10, 16, 26))
        d.ellipse([20, 18, 40, 38], fill=(240, 48, 48))
        d.text((52, 14), "RTSP 720P@30  LIVE", fill=(245, 248, 255), font=f_hud)
        d.rectangle([0, h - 58, w, h], fill=(10, 16, 26))
        d.text((18, h - 44), "UDP STREAM  H.264  2.4G", fill=(120, 214, 255), font=f_sm)

    img.save(os.path.join(OUT_DIR, filename))


def make_battery_label_texture():
    """White/silver LiPo pack spec label sticker."""
    w, h = 512, 256
    img = Image.new("RGB", (w, h), (236, 239, 244))
    d = ImageDraw.Draw(img)
    d.rectangle([8, 8, w - 9, h - 9], outline=(160, 168, 178), width=3)

    # Checkered silver-dark edge strip (seen in top-down real photo!)
    for ix in range(4):
        for iy in range(14):
            c = (46, 52, 60) if (ix + iy) % 2 == 0 else (216, 222, 230)
            d.rectangle([w - 76 + ix * 16, 16 + iy * 16, w - 60 + ix * 16, 32 + iy * 16], fill=c)

    f1 = load_font(30, bold=True)
    f2 = load_font(20, bold=False)
    d.text((28, 26), "12V 3S Li-Ion Pack", fill=(22, 34, 52), font=f1)
    d.line([(28, 68), (w - 92, 68)], fill=(42, 92, 168), width=3)
    d.text((28, 86),  "Nominal: 11.1V  2600mAh", fill=(44, 50, 58), font=f2)
    d.text((28, 120), "Charge:  12.6V  Max 3A", fill=(44, 50, 58), font=f2)
    d.text((28, 154), "Protection: BMS Integrated", fill=(44, 50, 58), font=f2)
    d.text((28, 194), "2026 NUEDC-H  POWER", fill=(30, 86, 168), font=load_font(22, bold=True))

    img.save(os.path.join(OUT_DIR, "battery_label.png"))


def make_tire_tread_bump():
    """Seamless geometric labyrinth rubber tire tread heightmap."""
    w, h = 1024, 512
    img = Image.new("L", (w, h), 210)
    d = ImageDraw.Draw(img)

    # Create repeating geometric block/channel tread resembling WHEELTEC 65mm rubber tires
    cols = 16
    rows = 4
    cw = w // cols
    rh = h // rows
    for c in range(cols):
        for r in range(rows):
            x0 = c * cw
            y0 = r * rh
            # Grooves (darker = recessed)
            d.rectangle([x0 + 4, y0 + 6, x0 + cw - 4, y0 + rh - 6], outline=40, width=7)
            if (c + r) % 2 == 0:
                d.line([(x0 + 16, y0 + 22), (x0 + cw - 16, y0 + 22), (x0 + cw - 16, y0 + rh - 22)], fill=35, width=7)
            else:
                d.line([(x0 + cw - 16, y0 + 22), (x0 + 16, y0 + 22), (x0 + 16, y0 + rh - 22)], fill=35, width=7)

    # Center circumferential channel
    d.rectangle([0, h // 2 - 6, w, h // 2 + 6], fill=30)
    img.save(os.path.join(OUT_DIR, "tire_tread_bump.png"))


def make_qc_pass_sticker():
    """Round blue/silver QC PASS 03 sticker."""
    w, h = 256, 256
    img = Image.new("RGB", (w, h), (30, 44, 72))
    d = ImageDraw.Draw(img)
    d.ellipse([10, 10, w - 10, h - 10], fill=(38, 62, 102), outline=(215, 224, 236), width=8)
    f = load_font(44, bold=True)
    d.text((88, 42), "QC", fill=(238, 244, 252), font=f)
    d.text((54, 102), "PASS", fill=(238, 244, 252), font=f)
    d.text((92, 166), "03", fill=(180, 214, 248), font=load_font(38, bold=True))
    img.save(os.path.join(OUT_DIR, "qc_pass_sticker.png"))


if __name__ == "__main__":
    make_ruler_texture()
    make_mspm0_texture()
    make_carrier_pcb_texture()
    make_oled_texture()
    make_x42s_oled_texture()
    make_k230_screen_texture("k230_screen_main.png", "vision")
    make_k230_screen_texture("k230_screen_fpv.png", "fpv")
    make_battery_label_texture()
    make_tire_tread_bump()
    make_qc_pass_sticker()
    print(f"Generated textures in {OUT_DIR}")

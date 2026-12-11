"""Cable routing pictures (python make_cable_routing.py):
  ../cable_routing.png  top view of the deck: where every cable comes up and goes
  ../esp32_pins.png     which wire goes on which ESP32 pin
Coordinates in mm from cad/wheel_biped.scad: +x = robot's right, +y = front."""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon, FancyBboxPatch, RegularPolygon

HERE = os.path.dirname(os.path.abspath(__file__))
ORG, RED, BLK, BLU, GRN, PUR, YEL, GRY = "#f08c00", "#e03131", "#212529", "#1c7ed6", "#2f9e44", "#7048e8", "#d4a000", "#868e96"

def octo(w, d, c):
    return [(-w/2+c, -d/2), (w/2-c, -d/2), (w/2, -d/2+c), (w/2, d/2-c), (w/2-c, d/2), (-w/2+c, d/2), (-w/2, d/2-c), (-w/2, -d/2+c)]

def num(ax, x, y, n, c):
    ax.text(x, y, str(n), ha="center", va="center", fontsize=10, weight="bold", color="white", zorder=20,
            bbox=dict(boxstyle="circle,pad=0.25", fc=c, ec="white", lw=1.5))

# ------------------------------------------------------------------ top view
fig, ax = plt.subplots(figsize=(12, 10), dpi=130)
ax.set_aspect("equal"); ax.axis("off"); ax.set_xlim(-95, 95); ax.set_ylim(-62, 62)
ax.add_patch(Polygon(octo(104, 84, 8), closed=True, fc="#f1f3f5", ec="#555", lw=2, zorder=1))
for sx in (-1, 1):
    ax.add_patch(Rectangle((46 if sx > 0 else -78, -40), 32, 80, fc="#2f6fd0", alpha=0.07, ec="none", zorder=0))
    ax.text(sx*62, -48, ("RIGHT" if sx > 0 else "LEFT") + " leg", ha="center", fontsize=10, color="#2f6fd0")
ax.annotate("", xy=(0, 60), xytext=(0, 48), arrowprops=dict(arrowstyle="-|>", lw=2.5, color="#333"))
ax.text(3, 53, "FRONT", fontsize=12, weight="bold", color="#333")
for sx in (-1, 1):
    ax.add_patch(FancyBboxPatch((sx*12-7.2, 22.8), 14.4, 6.4, boxstyle="round,pad=0.8", fc="white", ec="#555", zorder=3))
    for y in (-12, 0, 12):
        ax.add_patch(RegularPolygon((sx*44, y), 6, radius=4.5, fc="white", ec="#555", zorder=3))
ax.add_patch(FancyBboxPatch((-6.2, -5.2), 12.4, 6.4, boxstyle="round,pad=0.8", fc="white", ec="#555", zorder=3))

def board(x, y, w, h, name, fc, ls="-", z=4, fs=9):
    ax.add_patch(Rectangle((x-w/2, y-h/2), w, h, fc=fc, ec="#222", lw=1.5, ls=ls, zorder=z))
    ax.text(x, y, name, ha="center", va="center", fontsize=fs, color="white", weight="bold", zorder=z+0.1)
board(0, -22, 63, 25.4, "ESP32-S3\n(on the posts)", "#1d3557", z=5)
ax.add_patch(Rectangle((29, -26), 5, 8, fc="#adb5bd", ec="#222", zorder=6)); ax.text(35.5, -22, "USB", fontsize=8, va="center", zorder=6)
for i in range(22):
    ax.plot(-26.67 + i*2.54, -33.43, "s", ms=3.3, color="#ffd43b", zorder=7)
    ax.plot(-26.67 + i*2.54, -10.57, "s", ms=3.3, color="#ced4da", zorder=7)
ax.text(-34, -33.4, "J1", ha="right", va="center", fontsize=9, weight="bold", zorder=12)
ax.text(-34, -10.6, "J3", ha="right", va="center", fontsize=9, weight="bold", zorder=12)
board(0, 6, 21, 16, "MPU6050", "#0b3d91", fs=8)
board(-36, 22, 24, 21, "MX1508", "#c92a2a")
board(36, 22, 30, 20, "SERVO\nBUS", "#2b8a3e", fs=8)

def wire(pts, c, lw=3, ls="-", z=9):
    xs, ys = zip(*pts); ax.plot(xs, ys, color=c, lw=lw, ls=ls, zorder=z, solid_capstyle="round")
# 1 servo cables up the front slots to the bus
wire([(12, 26), (16, 31), (28, 31)], ORG, 5); wire([(-12, 26), (-8, 34), (32, 34), (34, 32)], ORG, 5)
num(ax, -12, 37, 1, ORG)
# 2 servo signal wires bus -> J1 (under the board)
wire([(36, 12), (36, 4), (14, 4), (14, -9)], ORG, 2, "--"); num(ax, 26, 4, 2, ORG)
# 3 motor wires
wire([(-80, -12), (-44, -12), (-44, 6), (-40, 11.5)], BLU, 4); num(ax, -62, -12, 3, BLU)
wire([(80, -12), (44, -12), (44, 0), (-14, 0), (-14, 14), (-24, 14)], GRN, 4); num(ax, 62, -12, 3, GRN)
# 4 MX1508 IN1-4 -> J1 (under the board)
wire([(-36, 11.5), (-36, 4), (-15, 4), (-15, -9)], PUR, 2, "--"); num(ax, -27, 4, 4, PUR)
# 5 MPU -> J1
wire([(0, -2), (0, -9)], YEL, 2, "--"); num(ax, 4.5, -5.5, 5, YEL)
# 6 battery wires down through the top plate's centre hole
wire([(-2, 1), (-28, 1), (-28, 11.5)], RED, 3, ":"); wire([(2, 1), (22, 1), (22, 12)], RED, 3, "-.")
num(ax, -20, 7, 6, RED); num(ax, 22, 7.2, 6, RED)
ax.text(0, -44, "Wires to the ESP32 run UNDER the board (it sits on 24 mm posts) and plug onto its pins from below.",
        ha="center", fontsize=9, color="#333")
ax.set_title("Where the cables go (deck seen from above)", fontsize=14, weight="bold")
legend = [
    (1, ORG, "Servo cables: up through the front slots (left servos left slot, right servos right slot), plug into the servo bus"),
    (2, ORG, "4 servo signal wires: servo bus orange pins → ESP32 J1 pins 10, 11, 12, 13"),
    (3, BLU, "Motor wires: along link B, slack loop at the hip, up through the rear side hole, into MX1508 motor A (left) / B (right)"),
    (4, PUR, "MX1508 IN1 to IN4 → ESP32 J1 pins 4, 5, 6, 7"),
    (5, YEL, "MPU6050: VCC → 3V3, GND → G, SDA → 8, SCL → 9"),
    (6, RED, "Batteries (on the top plate): pack 1 → servo bus, pack 2 → MX1508 + MP1584 (under the ESP32)"),
]
for k, (n, c, t) in enumerate(legend):
    y = -52 - k*5.2
    num(ax, -90, y, n, c); ax.text(-86, y, t, va="center", fontsize=9)
ax.set_ylim(-84, 62)
fig.savefig(os.path.join(HERE, "..", "cable_routing.png"), bbox_inches="tight")

# ------------------------------------------------------------------ ESP32 pin map
fig, ax = plt.subplots(figsize=(14, 8), dpi=130)
ax.axis("off"); ax.set_xlim(-2, 24); ax.set_ylim(-7.5, 6.5)
ax.add_patch(Rectangle((-0.8, -1.3), 23.6, 2.6, fc="#1d3557", ec="#222", zorder=1))
ax.add_patch(Rectangle((21.2, -0.5), 1.6, 1.0, fc="#adb5bd", ec="#222", zorder=2)); ax.text(22.0, 0, "USB", ha="center", va="center", fontsize=8, zorder=3)
ax.add_patch(Rectangle((-0.6, -1.0), 5, 2.0, fc="#495057", ec="#222", zorder=2)); ax.text(1.9, 0, "module\n(antenna end)", ha="center", va="center", fontsize=8, color="white", zorder=3)
ax.text(11, 0, "ESP32-S3 DevKitC-1, seen from above. USB end → robot's RIGHT side", ha="center", va="center", color="white", fontsize=10, weight="bold", zorder=3)
J1 = ["3V3", "3V3", "RST", "4", "5", "6", "7", "15", "16", "17", "18", "8", "3", "46", "9", "10", "11", "12", "13", "14", "5V", "G"]
use1 = {0: ("MPU VCC", YEL), 3: ("MX IN1", PUR), 4: ("MX IN2", PUR), 5: ("MX IN3", PUR), 6: ("MX IN4", PUR),
        11: ("MPU SDA", YEL), 14: ("MPU SCL", YEL), 15: ("servo RF", ORG), 16: ("servo RR", ORG), 17: ("servo LF", ORG),
        18: ("servo LR", ORG), 20: ("MP1584 OUT+ (power jumper)", RED), 21: ("MPU GND + MP1584 OUT−", BLK)}
J3 = ["G", "TX", "RX", "1", "2", "42", "41", "40", "39", "38", "37", "36", "35", "0", "45", "48", "47", "21", "20", "19", "G", "G"]
use3 = {3: ("battery sense\n(22k / 10k)", GRN)}
for i in range(22):
    x = i + 0.5
    for row, names, use, y, ty in ((1, J1, use1, -1.0, -1.65), (3, J3, use3, 1.0, 1.65)):
        c = use[i][1] if i in use else "#ced4da"
        ax.plot(x, y, "s", ms=11, color=c, mec="#222", zorder=4)
        ax.text(x, ty, names[i], ha="center", va="center", fontsize=8, zorder=4)
        if i in use:
            ax.text(x, y + (2.0 if y > 0 else -2.0), use[i][0].replace("\n", " "), ha="center", va="bottom" if y > 0 else "top",
                    fontsize=9, color=c if c != BLK else "#222", weight="bold", rotation=90)
ax.text(-1.4, -1.0, "J1\n(back)", ha="center", va="center", fontsize=10, weight="bold")
ax.text(-1.4, 1.0, "J3\n(front)", ha="center", va="center", fontsize=10, weight="bold")
ax.set_title("ESP32 pins: which wire goes where", fontsize=14, weight="bold")
fig.savefig(os.path.join(HERE, "..", "esp32_pins.png"), bbox_inches="tight")
print("wrote cable_routing.png and esp32_pins.png")

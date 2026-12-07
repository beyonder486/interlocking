"""
RailFlags — Railway Interlocking Simulation
============================================
Run: python rail.py
Start the Wokwi simulation first to mirror simulator states to its relays/LEDs.

Controls:
  SPACE     → Pause / Resume train
  P         → Toggle Point 1 (Normal/Reverse: B/C)
  Q         → Toggle Point 2 status (Normal/Reverse)
  E         → Emergency Stop
  UP/DOWN   → Increase / Decrease speed
  ESC       → Quit
"""

import pygame
import sys
import time
import math
import serial

pygame.init()

# ─── WINDOW ──────────────────────────────────────────────────────────────────
WIDTH, HEIGHT = 1100, 820
screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("RailFlags — Interlocking Simulation")
clock_fps = pygame.time.Clock()

# ─── FONTS ───────────────────────────────────────────────────────────────────
FONT_SM  = pygame.font.SysFont("Courier New", 13, bold=True)
FONT_MD  = pygame.font.SysFont("Courier New", 13)
FONT_LG  = pygame.font.SysFont("Courier New", 16, bold=True)
FONT_XL  = pygame.font.SysFont("Courier New", 20, bold=True)

# ─── COLOURS ─────────────────────────────────────────────────────────────────
BG         = (13,  17,  23)
PANEL      = (22,  27,  34)
BORDER     = (33,  38,  45)
RAIL_COL   = (139, 148, 158)
SLEEPER    = (48,  54,  61)
TRK_CLEAR  = (35,  134,  54)
TRK_OCC    = (218,  54,  51)
TRK_OVER   = (210, 153,  34)
TRAIN_BODY = (31,  111, 235)
TRAIN_WIN  = (205, 217, 229)
TEXT       = (230, 237, 243)
TEXT_DIM   = (139, 148, 158)
RED        = (218,  54,  51)
YELLOW     = (210, 153,  34)
GREEN      = (35,  134,  54)
BLUE       = (31,  111, 235)
WHITE      = (255, 255, 255)
BLACK      = (0,   0,   0)
DARK_RED   = (42,  13,  13)
DARK_GREEN = (13,  42,  19)

# ─── LAYOUT ──────────────────────────────────────────────────────────────────
# Track center lines
MAIN_Y     = 200
TRACK_B_Y  = MAIN_Y
TRACK_C_Y  = 310
# Panel X start
PANEL_X    = 760
# Track start/end X
TRACK_X0   = 40
TRACK_X1   = 740

# Point 1 X position (A branching point)
P1_X       = 380
BRANCH_X   = 470

# A is the shared approach; B and C are separate branch destinations.
SECTIONS = {
    "A": (TRACK_X0, P1_X),
    "B": (BRANCH_X, TRACK_X1),
    "C": (BRANCH_X, TRACK_X1),
}

# ─── STATE ───────────────────────────────────────────────────────────────────
state = {
    # Train position (center x)
    "train_x":   80.0,
    "train_route": "A",
    "train_speed": 2.0,
    "running":   True,

    # The linked points always occupy complementary positions.
    "point_contacts": {
        "P1_NORMAL": True,
        "P1_REVERSE": False,
        "P2_NORMAL": False,
        "P2_REVERSE": True,
    },

    # Track relay failures force the corresponding input LOW.
    "track_faults": {"T1": False, "T2": False, "T3": False, "T4": False},
    "occupied": {"T1": False, "T2": False, "T3": False, "T4": False},

    # Inputs from the normally-closed emergency stop and power monitor.
    "estop_pressed": False,
    "power_healthy": True,

    # Signal commands and independently simulated failed lamps.
    "signals": {"S1": "green", "S2": "green"},
    "lamp_failures": {
        "S1": {"red": False, "yellow": False, "green": False},
        "S2": {"red": False, "yellow": False, "green": False},
    },

    # Circuit state for the T1 channel
    "circuit": {
        "relay":  True,
        "opto":   True,
        "rc":     True,
        "schmitt":True,
        "gpio":   True,
    }
}
input_hitboxes = []

TRAIN_W = 70
TRAIN_H = 18

# ─── HELPERS ─────────────────────────────────────────────────────────────────
def draw_text(surf, text, x, y, font, color, align="left"):
    img = font.render(text, True, color)
    r = img.get_rect()
    if align == "center": r.center = (x, y)
    elif align == "right": r.right = x; r.top = y
    else: r.left = x; r.top = y
    surf.blit(img, r)

def draw_rail_line(surf, x0, y, x1, offset=8):
    pygame.draw.line(surf, RAIL_COL, (x0, y - offset), (x1, y - offset), 2)
    pygame.draw.line(surf, RAIL_COL, (x0, y + offset), (x1, y + offset), 2)
    for sx in range(x0, x1, 18):
        pygame.draw.line(surf, SLEEPER, (sx, y - 10), (sx, y + 10), 3)

def draw_section_bg(surf, x0, x1, y, occupied):
    color = DARK_RED if occupied else DARK_GREEN
    pygame.draw.rect(surf, color, (x0, y - 18, x1 - x0, 36))
    bar = TRK_OCC if occupied else TRK_CLEAR
    pygame.draw.rect(surf, bar, (x0, y - 18, x1 - x0, 3))

def draw_signal(surf, x, y, label, aspect, failed_lamps):
    colors = {"red": RED, "yellow": YELLOW, "green": GREEN}
    pygame.draw.line(surf, RAIL_COL, (x, y - 20), (x, y - 73), 2)
    pygame.draw.rect(surf, PANEL, (x - 11, y - 83, 22, 50))
    pygame.draw.rect(surf, BORDER, (x - 11, y - 83, 22, 50), 1)
    for index, color_name in enumerate(("red", "yellow", "green")):
        lit = aspect == color_name and not failed_lamps[color_name]
        color = colors[color_name] if lit else (55, 60, 66)
        pygame.draw.circle(surf, color, (x, y - 73 + index * 15), 5)
    draw_text(surf, label, x, y - 90, FONT_SM, TEXT_DIM, "center")

def draw_train(surf, x, y, width=TRAIN_W, height=TRAIN_H):
    body = pygame.Rect(x - width//2, y - height, width, height)
    pygame.draw.rect(surf, TRAIN_BODY, body, border_radius=3)
    for i in range(4):
        wx = x - width//2 + 8 + i * 14
        pygame.draw.rect(surf, TRAIN_WIN, (wx, y - height + 4, 9, 7))
    pygame.draw.circle(surf, SLEEPER, (x - width//2 + 10, y), 4)
    pygame.draw.circle(surf, SLEEPER, (x + width//2 - 10, y), 4)

def draw_turnout(surf, is_b_route):
    centerline = []
    for index in range(41):
        t = index / 40
        one_minus_t = 1 - t
        x = (
            one_minus_t**3 * P1_X
            + 3 * one_minus_t**2 * t * (P1_X + 78)
            + 3 * one_minus_t * t**2 * (BRANCH_X - 72)
            + t**3 * BRANCH_X
        )
        y = (
            one_minus_t**3 * MAIN_Y
            + 3 * one_minus_t**2 * t * MAIN_Y
            + 3 * one_minus_t * t**2 * TRACK_C_Y
            + t**3 * TRACK_C_Y
        )
        centerline.append((x, y))

    rails = {}
    for side in (-1, 1):
        points = []
        for index, (x, y) in enumerate(centerline):
            previous = centerline[max(0, index - 1)]
            following = centerline[min(len(centerline) - 1, index + 1)]
            dx = following[0] - previous[0]
            dy = following[1] - previous[1]
            length = math.hypot(dx, dy)
            points.append(
                (round(x - side * dy / length * 8),
                 round(y + side * dx / length * 8))
            )
        rails[side] = points
        pygame.draw.lines(surf, RAIL_COL, False, points, 3)

    for index in range(2, len(centerline) - 2, 3):
        previous = centerline[index - 1]
        following = centerline[index + 1]
        dx = following[0] - previous[0]
        dy = following[1] - previous[1]
        length = math.hypot(dx, dy)
        nx = -dy / length
        ny = dx / length
        x, y = centerline[index]
        pygame.draw.line(
            surf, SLEEPER,
            (round(x - nx * 13), round(y - ny * 13)),
            (round(x + nx * 13), round(y + ny * 13)),
            3,
        )

    blade_color = RED
    if is_b_route:
        # In the normal position, the blade lies along the straight route.
        pygame.draw.line(
            surf, blade_color,
            (P1_X + 8, MAIN_Y + 8),
            (P1_X + 78, MAIN_Y + 8),
            4,
        )
    else:
        # In reverse, the blade follows the diverging rail toward C.
        blade_points = rails[-1][:15]
        pygame.draw.lines(surf, blade_color, False, blade_points, 4)

    # Frog at the point where the diverging route leaves the straight route.
    frog_x = P1_X + 78
    frog_y = MAIN_Y + 8
    pygame.draw.line(
        surf, RAIL_COL, (frog_x - 5, frog_y - 5), (frog_x + 5, frog_y + 5), 2
    )

# ─── UPDATE LOGIC ────────────────────────────────────────────────────────────
def point_route(point):
    contacts = state["point_contacts"]
    normal = contacts[f"{point}_NORMAL"]
    reverse = contacts[f"{point}_REVERSE"]
    if normal and not reverse:
        return "normal"
    if reverse and not normal:
        return "reverse"
    return None


def set_point_position(point, position):
    contacts = state["point_contacts"]
    contacts[f"{point}_NORMAL"] = position == "normal"
    contacts[f"{point}_REVERSE"] = position == "reverse"

    other_point = "P2" if point == "P1" else "P1"
    other_position = "reverse" if position == "normal" else "normal"
    contacts[f"{other_point}_NORMAL"] = other_position == "normal"
    contacts[f"{other_point}_REVERSE"] = other_position == "reverse"


def point_status(point):
    contacts = state["point_contacts"]
    normal = contacts[f"{point}_NORMAL"]
    reverse = contacts[f"{point}_REVERSE"]
    if normal and reverse:
        return "FAULT: BOTH INPUTS HIGH", RED
    if not normal and not reverse:
        return "MOVING / UNDETECTED", YELLOW
    if normal:
        return "NORMAL CONFIRMED", GREEN
    return "REVERSE CONFIRMED", GREEN


def track_occupied(track):
    return state["occupied"][track] or state["track_faults"][track]


def track_input_high(track):
    return not track_occupied(track)


def signal_feedback_high(signal, color):
    return (
        state["signals"][signal] == color
        and not state["lamp_failures"][signal][color]
    )


def wokwi_channel_states():
    point_bits = state["point_contacts"]
    return (
        track_occupied("T1"),
        track_occupied("T2"),
        track_occupied("T3"),
        track_occupied("T4"),
        point_bits["P1_NORMAL"],
        point_bits["P1_REVERSE"],
        point_bits["P2_NORMAL"],
        point_bits["P2_REVERSE"],
        signal_feedback_high("S1", "red"),
        signal_feedback_high("S1", "yellow"),
        signal_feedback_high("S1", "green"),
        signal_feedback_high("S2", "red"),
        signal_feedback_high("S2", "yellow"),
        signal_feedback_high("S2", "green"),
        not state["estop_pressed"],
        state["power_healthy"],
    )


class WokwiBridge:
    def __init__(self):
        self.connection = None
        self.last_attempt = 0.0
        self.last_bits = None
        self.pending_bits = None
        self.pending_since = 0.0
        self.last_sent_at = 0.0
        self.receive_buffer = ""
        self.status = "WOKWI OFFLINE"
        self.last_error = None

    def sync(self, channel_states):
        now = time.monotonic()
        if self.connection is None:
            if now - self.last_attempt < 2.0:
                return
            self.last_attempt = now
            try:
                self.connection = serial.serial_for_url(
                    "rfc2217://localhost:4000",
                    baudrate=115200,
                    timeout=0,
                )
                self.connection.reset_input_buffer()
                self.last_bits = None
                self.pending_bits = None
                self.receive_buffer = ""
                print("Connected to Wokwi RFC2217 serial port.")
            except (serial.SerialException, OSError) as error:
                self.status = "WOKWI OFFLINE"
                message = str(error)
                if message != self.last_error:
                    print(f"Wokwi serial link unavailable: {message}")
                    self.last_error = message
                return

        try:
            waiting = self.connection.in_waiting
            if waiting:
                self.receive_buffer += self.connection.read(waiting).decode(
                    "ascii", errors="replace"
                )

            while "\n" in self.receive_buffer:
                response, self.receive_buffer = self.receive_buffer.split(
                    "\n", 1
                )
                response = response.strip()
                if response == "READY":
                    self.last_bits = None
                elif response.startswith("OK,"):
                    acknowledged_bits = response[3:]
                    if (
                        self.pending_bits is None
                        or acknowledged_bits != self.pending_bits
                    ):
                        raise serial.SerialException(
                            "ESP32 acknowledged an unexpected channel state."
                        )
                    self.last_bits = acknowledged_bits
                    self.pending_bits = None
                    self.last_sent_at = now
                    self.status = "WOKWI LINKED"
                    self.last_error = None
                elif response.startswith("ERR,"):
                    raise serial.SerialException(response)

            if (
                self.pending_bits is not None
                and now - self.pending_since > 2.0
            ):
                raise serial.SerialException(
                    "Timed out waiting for ESP32 acknowledgement."
                )

            bits = "".join("1" if active else "0" for active in channel_states)
            if self.pending_bits is not None:
                return
            if (
                bits == self.last_bits
                and now - self.last_sent_at < 1.0
            ):
                return

            payload = f"SET,{bits}\n".encode("ascii")
            if self.connection.write(payload) != len(payload):
                raise serial.SerialTimeoutException(
                    "Incomplete write to Wokwi serial port."
                )
            self.pending_bits = bits
            self.pending_since = now
            self.last_sent_at = now
            self.status = "WOKWI CONNECTING"
            self.last_error = None
        except (serial.SerialException, OSError) as error:
            print(f"Wokwi serial communication failed: {error}")
            self.connection.close()
            self.connection = None
            self.last_bits = None
            self.pending_bits = None
            self.receive_buffer = ""
            self.status = "WOKWI OFFLINE"
            self.last_error = str(error)

    def close(self):
        if self.connection is not None:
            self.connection.close()
            self.connection = None


def update_occupancy():
    tx = state["train_x"]
    route = state["train_route"]
    occupied = state["occupied"]
    for track in occupied:
        occupied[track] = False

    if route == "A":
        occupied["T1"] = SECTIONS["A"][0] <= tx < P1_X
    elif tx < BRANCH_X:
        occupied["T2"] = True
    elif route == "B":
        occupied["T3"] = True
    elif route == "C":
        occupied["T4"] = True


def update_signals():
    safe = not state["estop_pressed"] and state["power_healthy"]
    selected_route = point_route("P1")
    if selected_route == "normal":
        destination = "T3"
    elif selected_route == "reverse":
        destination = "T4"
    else:
        destination = None

    if not safe or track_occupied("T1") or track_occupied("T2") \
            or destination is None:
        state["signals"]["S1"] = "red"
    elif track_occupied(destination):
        state["signals"]["S1"] = "yellow"
    else:
        state["signals"]["S1"] = "green"

    if not safe or track_occupied("T3"):
        state["signals"]["S2"] = "red"
    elif track_occupied("T2"):
        state["signals"]["S2"] = "yellow"
    else:
        state["signals"]["S2"] = "green"


def update_circuit():
    a_clear = track_input_high("T1")
    c = state["circuit"]
    c["relay"]   = a_clear
    c["opto"]    = a_clear
    c["rc"]      = a_clear
    c["schmitt"] = a_clear
    c["gpio"]    = a_clear


def move_train():
    if (not state["running"] or state["estop_pressed"]
            or not state["power_healthy"]):
        return

    tx = state["train_x"]
    spd = state["train_speed"]

    tx += spd
    if state["train_route"] == "A" and tx >= P1_X:
        route = point_route("P1")
        if route is None:
            return
        state["train_route"] = "B" if route == "normal" else "C"
    elif tx > TRACK_X1:
        # Start the next pass at A; B and C themselves never rejoin.
        tx = TRACK_X0 + 10
        state["train_route"] = "A"

    state["train_x"] = tx

# ─── DRAW INPUT PANEL ────────────────────────────────────────────────────────
def draw_panel(surf):
    # Panel background
    pygame.draw.rect(surf, PANEL, (PANEL_X, 40, WIDTH - PANEL_X, HEIGHT - 40))
    pygame.draw.line(surf, BORDER, (PANEL_X, 40), (PANEL_X, HEIGHT), 1)

    px = PANEL_X + 10
    py = 50
    input_hitboxes.clear()

    def section_title(title):
        nonlocal py
        pygame.draw.line(surf, BORDER, (px, py + 14), (WIDTH - 10, py + 14), 1)
        draw_text(surf, title, px, py, FONT_SM, TEXT_DIM)
        py += 20

    def input_row(ch, name, high, toggle=None):
        nonlocal py
        col_val = GREEN if high else RED
        bg_val  = DARK_GREEN if high else DARK_RED
        lbl = "HIGH" if high else "LOW "

        draw_text(surf, ch,   px,       py, FONT_SM, TEXT_DIM)
        draw_text(surf, name, px + 35,  py, FONT_SM, TEXT)
        status_rect = pygame.Rect(WIDTH - 65, py - 2, 52, 16)
        pygame.draw.rect(surf, bg_val, status_rect, border_radius=2)
        pygame.draw.rect(surf, col_val, status_rect, 1, border_radius=2)
        draw_text(surf, lbl, WIDTH - 62, py, FONT_SM, col_val)
        if toggle is not None:
            input_hitboxes.append((status_rect.copy(), toggle))
        py += 18

    # BOARD 1
    section_title("BOARD 1 — Track & Point")
    for channel, track in enumerate(("T1", "T2", "T3", "T4"), start=1):
        input_row(
            f"IN{channel}", f"{track} Occupancy",
            track_input_high(track), ("track_fault", track)
        )
    for channel, contact in enumerate(
            ("P1_NORMAL", "P1_REVERSE", "P2_NORMAL", "P2_REVERSE"),
            start=5):
        input_row(
            f"IN{channel}", contact.replace("_", " ").title(),
            state["point_contacts"][contact], ("point_contact", contact)
        )
    for point in ("P1", "P2"):
        status, color = point_status(point)
        draw_text(surf, f"{point}: {status}", px + 35, py, FONT_SM, color)
        py += 16

    py += 6
    # BOARD 2
    section_title("BOARD 2 — Signal & Safety")
    signal_inputs = (
        ("S1", "red"), ("S1", "yellow"), ("S1", "green"),
        ("S2", "red"), ("S2", "yellow"), ("S2", "green"),
    )
    for channel, (signal, color) in enumerate(signal_inputs, start=1):
        input_row(
            f"IN{channel}", f"{signal} {color.title()} Feedback",
            signal_feedback_high(signal, color),
            ("lamp_failure", (signal, color))
        )
    input_row(
        "IN7", "Emergency Stop (NC)",
        not state["estop_pressed"], ("estop", None)
    )
    input_row(
        "IN8", "Power Healthy",
        state["power_healthy"], ("power", None)
    )

    py += 6
    # CIRCUIT STATE
    section_title("CIRCUIT — T1 Track Channel")
    c = state["circuit"]
    stages = [
        ("Relay",          c["relay"]),
        ("Optocoupler",    c["opto"]),
        ("RC Filter",      c["rc"]),
        ("Schmitt Trigger",c["schmitt"]),
        ("ESP32 GPIO4",    c["gpio"]),
    ]
    for name, on in stages:
        col = GREEN if on else RED
        lbl = "HIGH" if on else "LOW "
        pygame.draw.circle(surf, col, (px + 5, py + 6), 4)
        draw_text(surf, name, px + 15, py, FONT_SM, TEXT)
        draw_text(surf, lbl, WIDTH - 62, py, FONT_SM, col)
        py += 17

    py += 10
    # CONTROLS HINT
    section_title("CONTROLS")
    hints = [
        "SPACE  Pause / Resume",
        "P      Toggle P1 Normal / Reverse",
        "Q      Toggle P2 status",
        "E      Toggle Emergency Stop",
        "UP/DN  Speed",
        "ESC    Quit",
    ]
    for h in hints:
        draw_text(surf, h, px, py, FONT_SM, TEXT_DIM)
        py += 15
    draw_text(surf, "Click a status to simulate device.", px, py + 2,
              FONT_SM, TEXT_DIM)
    py += 17
    for note in (
        "T1=A, T2=throat, T3=B, T4=C",
        "Track LOW = train or relay fault",
        "Point proof: exactly one position active",
        "P1/P2 are complementary",
        "E-stop NC: HIGH=OK, LOW=pressed",
        "Power LOW forces both signals RED",
    ):
        draw_text(surf, note, px, py, FONT_SM, TEXT_DIM)
        py += 14


def handle_panel_click(position):
    for rect, (kind, value) in input_hitboxes:
        if not rect.collidepoint(position):
            continue
        if kind == "track_fault":
            state["track_faults"][value] = not state["track_faults"][value]
        elif kind == "point_contact":
            if state["estop_pressed"] or not state["power_healthy"]:
                return
            if not state["point_contacts"][value]:
                point = value[:2]
                position = (
                    "normal" if value.endswith("_NORMAL") else "reverse"
                )
                set_point_position(point, position)
        elif kind == "lamp_failure":
            signal, color = value
            failures = state["lamp_failures"][signal]
            failures[color] = not failures[color]
        elif kind == "estop":
            state["estop_pressed"] = not state["estop_pressed"]
        elif kind == "power":
            state["power_healthy"] = not state["power_healthy"]
        return


def draw_equipment_panel(surf):
    panel = pygame.Rect(40, 425, 700, 370)
    pygame.draw.rect(surf, PANEL, panel, border_radius=5)
    pygame.draw.rect(surf, BORDER, panel, 1, border_radius=5)
    draw_text(surf, "FIELD EQUIPMENT — LIVE DEVICE STATUS",
              52, 434, FONT_MD, TEXT)

    def card(rect, title):
        pygame.draw.rect(surf, BG, rect, border_radius=4)
        pygame.draw.rect(surf, BORDER, rect, 1, border_radius=4)
        draw_text(surf, title, rect.x + 8, rect.y + 6, FONT_SM, TEXT_DIM)

    def led(x, y, active, color=GREEN, radius=5):
        pygame.draw.circle(surf, color if active else (55, 60, 66),
                           (x, y), radius)
        pygame.draw.circle(surf, BORDER, (x, y), radius, 1)

    track_card = pygame.Rect(50, 455, 680, 85)
    card(track_card, "TRACK CIRCUIT RELAYS  |  HIGH = CLEAR / ENERGISED")
    for index, track in enumerate(("T1", "T2", "T3", "T4")):
        x = 60 + index * 166
        high = track_input_high(track)
        occupied = state["occupied"][track]
        relay_color = GREEN if high else RED
        pygame.draw.rect(surf, (30, 36, 43), (x, 477, 154, 53), border_radius=3)
        pygame.draw.rect(surf, BORDER, (x, 477, 154, 53), 1, border_radius=3)
        draw_text(surf, track, x + 6, 480, FONT_SM, TEXT)
        led(x + 140, 486, high, relay_color, 4)
        draw_text(surf, "COIL", x + 7, 500, FONT_SM, TEXT_DIM)
        pygame.draw.rect(surf, relay_color, (x + 39, 499, 36, 13), 1)
        pygame.draw.line(surf, relay_color, (x + 44, 505), (x + 70, 505), 2)
        draw_text(surf, "CONTACT", x + 81, 500, FONT_SM, TEXT_DIM)
        draw_text(
            surf, "CLOSED" if high else "OPEN",
            x + 81, 514, FONT_SM, relay_color
        )
        if not high:
            draw_text(
                surf, "TRAIN" if occupied else "LOW",
                x + 6, 514, FONT_SM, relay_color
            )

    point_card = pygame.Rect(50, 548, 330, 93)
    card(point_card, "POINT END-DETECTION SWITCHES")
    for index, point in enumerate(("P1", "P2")):
        x = 64
        y = 576 + index * 31
        draw_text(surf, point, x, y, FONT_SM, TEXT)
        for position, offset in (("NORMAL", 42), ("REVERSE", 150)):
            high = state["point_contacts"][f"{point}_{position}"]
            draw_text(
                surf, "N" if position == "NORMAL" else "R",
                x + offset, y, FONT_SM, TEXT_DIM
            )
            led(x + offset + 18, y + 7, high)
            draw_text(
                surf, "CLOSED" if high else "OPEN",
                x + offset + 27, y, FONT_SM,
                GREEN if high else TEXT_DIM
            )

    proving_card = pygame.Rect(390, 548, 340, 93)
    card(proving_card, "SIGNAL LAMP-PROVING RELAYS")
    for index, (signal, color) in enumerate(
            (("S1", "red"), ("S1", "yellow"), ("S1", "green"),
             ("S2", "red"), ("S2", "yellow"), ("S2", "green"))):
        column = index % 3
        row = index // 3
        x = 402 + column * 108
        y = 576 + row * 32
        high = signal_feedback_high(signal, color)
        device_color = {"red": RED, "yellow": YELLOW, "green": GREEN}[color]
        pygame.draw.rect(surf, (30, 36, 43), (x, y, 96, 29), border_radius=3)
        pygame.draw.rect(surf, BORDER, (x, y, 96, 29), 1, border_radius=3)
        led(x + 10, y + 14, high, device_color, 4)
        draw_text(surf, f"{signal} {color.upper()}",
                  x + 19, y + 3, FONT_SM, TEXT)
        draw_text(surf, "PROVED" if high else "NO PROOF",
                  x + 19, y + 17, FONT_SM,
                  device_color if high else TEXT_DIM)

    safety_card = pygame.Rect(50, 649, 680, 135)
    card(safety_card, "SAFETY DEVICES  |  CLICK BOARD 2 INPUTS TO TEST")

    # Normally-closed emergency stop with visible contact state.
    pygame.draw.rect(surf, (30, 36, 43), (62, 675, 206, 94), border_radius=4)
    pygame.draw.rect(surf, BORDER, (62, 675, 206, 94), 1, border_radius=4)
    draw_text(surf, "EMERGENCY STOP", 72, 681, FONT_SM, TEXT)
    estop_ok = not state["estop_pressed"]
    pygame.draw.rect(
        surf, RED if not estop_ok else (75, 25, 25),
        (78, 700, 42, 28), border_radius=8
    )
    pygame.draw.rect(
        surf, RED if not estop_ok else (112, 38, 38),
        (84, 694, 30, 12), border_radius=6
    )
    draw_text(surf, "NC CONTACT", 132, 700, FONT_SM, TEXT_DIM)
    draw_text(
        surf, "CLOSED" if estop_ok else "OPEN / PRESSED",
        132, 716, FONT_SM, GREEN if estop_ok else RED
    )

    # UPS / 24 V field-supply cabinet with battery charge and health relay.
    ups_ok = state["power_healthy"]
    pygame.draw.rect(surf, (30, 36, 43), (280, 675, 438, 94), border_radius=4)
    pygame.draw.rect(surf, BORDER, (280, 675, 438, 94), 1, border_radius=4)
    draw_text(surf, "UPS  /  24 V FIELD SUPPLY", 291, 681, FONT_SM, TEXT)
    ups_body = pygame.Rect(296, 702, 84, 50)
    pygame.draw.rect(surf, (18, 23, 29), ups_body, border_radius=4)
    pygame.draw.rect(surf, GREEN if ups_ok else RED, ups_body, 2, border_radius=4)
    pygame.draw.rect(surf, GREEN if ups_ok else RED, (326, 697, 24, 5))
    for cell in range(4):
        cell_color = GREEN if ups_ok else (65, 39, 39)
        pygame.draw.rect(surf, cell_color, (304 + cell * 16, 713, 12, 25))
    led(395, 712, ups_ok, GREEN if ups_ok else RED, 6)
    draw_text(surf, "POWER HEALTHY" if ups_ok else "POWER FAILED",
              409, 704, FONT_SM, GREEN if ups_ok else RED)
    draw_text(surf, "24 V MONITOR RELAY", 409, 723, FONT_SM, TEXT_DIM)
    draw_text(surf, "IN8 HIGH" if ups_ok else "IN8 LOW",
              409, 741, FONT_SM, GREEN if ups_ok else RED)


# ─── DRAW TRACK ──────────────────────────────────────────────────────────────
def draw_track(surf, wokwi_status):
    surf.fill(BG)

    # Header
    pygame.draw.rect(surf, PANEL, (0, 0, WIDTH, 40))
    pygame.draw.line(surf, BORDER, (0, 40), (WIDTH, 40), 1)
    draw_text(surf, "RAILFLAGS — INTERLOCKING SIMULATION",
              20, 12, FONT_LG, TEXT_DIM)

    now = time.strftime("%H:%M:%S")
    draw_text(surf, now, PANEL_X - 80, 12, FONT_MD, TEXT_DIM)
    link_color = {
        "WOKWI LINKED": GREEN,
        "WOKWI CONNECTING": YELLOW,
    }.get(wokwi_status, RED)
    draw_text(surf, wokwi_status, PANEL_X - 225, 12, FONT_SM, link_color)

    # Speed indicator
    draw_text(surf, f"SPD:{state['train_speed']:.0f}", 20, 50, FONT_SM, TEXT_DIM)

    # E-STOP indicator
    if state["estop_pressed"] or not state["power_healthy"]:
        pygame.draw.rect(surf, (80, 0, 0), (0, 40, PANEL_X, HEIGHT - 40))
        safe_message = (
            "! EMERGENCY STOP ACTIVE !"
            if state["estop_pressed"] else "! FIELD POWER UNHEALTHY !"
        )
        draw_text(surf, safe_message,
                  PANEL_X // 2, HEIGHT // 2, FONT_XL, RED, "center")

    # ── TRACK A: shared approach ──
    draw_section_bg(surf, SECTIONS["A"][0], SECTIONS["A"][1],
                    MAIN_Y, track_occupied("T1"))
    draw_rail_line(surf, SECTIONS["A"][0], MAIN_Y, SECTIONS["A"][1])
    draw_text(surf, "A", SECTIONS["A"][0] + 8, MAIN_Y + 14, FONT_SM,
              TRK_OCC if track_occupied("T1") else TRK_CLEAR)

    # Track circuit T2 covers the turnout throat.
    draw_section_bg(
        surf, P1_X, BRANCH_X, MAIN_Y, track_occupied("T2")
    )

    # ── TRACK B: straight continuation of A ──
    draw_section_bg(
        surf, P1_X, TRACK_X1, TRACK_B_Y, track_occupied("T3")
    )
    draw_rail_line(surf, P1_X, TRACK_B_Y, TRACK_X1)
    draw_text(surf, "B", P1_X + 8, TRACK_B_Y + 14, FONT_SM,
              TRK_OCC if track_occupied("T3") else TRK_CLEAR)

    # ── TRACK C: separate diverging route ──
    draw_section_bg(
        surf, BRANCH_X, TRACK_X1, TRACK_C_Y, track_occupied("T4")
    )
    draw_rail_line(surf, BRANCH_X, TRACK_C_Y, TRACK_X1)
    draw_text(surf, "C", BRANCH_X + 8, TRACK_C_Y + 14, FONT_SM,
              TRK_OCC if track_occupied("T4") else TRK_CLEAR)

    for branch_y in (TRACK_B_Y, TRACK_C_Y):
        pygame.draw.line(surf, RAIL_COL,
                         (TRACK_X1, branch_y - 10),
                         (TRACK_X1, branch_y + 10), 3)

    # ── TURNOUT: B stays straight while C diverges through the switch ──
    selected_is_b = point_route("P1") != "reverse"
    draw_turnout(surf, selected_is_b)
    if point_route("P1") is None:
        pygame.draw.line(
            surf, RED, (P1_X - 5, MAIN_Y - 5), (P1_X + 5, MAIN_Y + 5), 3
        )
        pygame.draw.line(
            surf, RED, (P1_X - 5, MAIN_Y + 5), (P1_X + 5, MAIN_Y - 5), 3
        )
    draw_signal(
        surf, P1_X - 60, MAIN_Y, "S1", state["signals"]["S1"],
        state["lamp_failures"]["S1"]
    )
    draw_signal(
        surf, BRANCH_X + 90, MAIN_Y, "S2", state["signals"]["S2"],
        state["lamp_failures"]["S2"]
    )

    # ── TRAIN ──
    route = state["train_route"]
    if route == "A":
        train_y = MAIN_Y
    else:
        target_y = TRACK_B_Y if route == "B" else TRACK_C_Y
        branch_progress = min(
            1.0,
            max(0.0, (state["train_x"] - P1_X) / (BRANCH_X - P1_X))
        )
        train_y = MAIN_Y + (target_y - MAIN_Y) * branch_progress
    draw_train(surf, int(state["train_x"]), int(train_y))

    # ── FIELD DEVICES ──
    draw_equipment_panel(surf)

    # ── PANEL ──
    draw_panel(surf)


# ─── MAIN LOOP ───────────────────────────────────────────────────────────────
def main():
    running = True
    wokwi = WokwiBridge()
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                handle_panel_click(event.pos)

            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_SPACE:
                    state["running"] = not state["running"]
                elif event.key == pygame.K_e:
                    state["estop_pressed"] = not state["estop_pressed"]
                    if not state["estop_pressed"]:
                        state["running"] = True
                elif event.key in (pygame.K_p, pygame.K_q):
                    if state["estop_pressed"] or not state["power_healthy"]:
                        continue
                    point = "P1" if event.key == pygame.K_p else "P2"
                    target = (
                        "reverse"
                        if point_route(point) == "normal" else "normal"
                    )
                    set_point_position(point, target)
                elif event.key == pygame.K_UP:
                    state["train_speed"] = min(8, state["train_speed"] + 0.5)
                elif event.key == pygame.K_DOWN:
                    state["train_speed"] = max(0.5, state["train_speed"] - 0.5)

        update_occupancy()
        update_signals()
        move_train()
        update_occupancy()
        update_signals()
        update_circuit()
        wokwi.sync(wokwi_channel_states())
        draw_track(screen, wokwi.status)
        pygame.display.flip()
        clock_fps.tick(60)

    wokwi.close()
    pygame.quit()
    sys.exit()


if __name__ == "__main__":
    main()
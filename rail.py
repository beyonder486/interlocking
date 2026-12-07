"""
RailFlags — Railway Interlocking Simulation (Reversed 8-Channel Board 0 + MQTT)
===============================================================================
Run: python rail.py
Publishes 8-channel fail-safe Board 0 (IN8 down to IN1) states over MQTT
to broker.hivemq.com (retain=True) for the physical ESP32 input board and live dashboard.

Controls:
  SPACE     → Pause / Resume train
  P         → Toggle Point 1 (Normal/Reverse: B/C)
  E         → Toggle Emergency Stop (IN2)
  UP/DOWN   → Increase / Decrease speed
  ESC       → Quit
"""

import json
import math
import sys
import time

import paho.mqtt.client as mqtt
import pygame

MQTT_BROKER = "broker.hivemq.com"
MQTT_PORT = 1883
MQTT_TOPIC = "railflags/kuet_demo/sim_in"
MQTT_HEARTBEAT_S = 1.0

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

TRAIN_CAR_COUNT = 4
TRAIN_CAR_WIDTH = 52
TRAIN_CAR_HEIGHT = 18
TRAIN_CAR_GAP = 8
TRAIN_CAR_SPACING = TRAIN_CAR_WIDTH + TRAIN_CAR_GAP
TRAIN_CONSIST_LENGTH = (
    TRAIN_CAR_WIDTH + (TRAIN_CAR_COUNT - 1) * TRAIN_CAR_SPACING
)
TRAIN_REAR_OFFSET = TRAIN_CONSIST_LENGTH - TRAIN_CAR_WIDTH // 2

# ─── STATE ───────────────────────────────────────────────────────────────────
state = {
    # Train position (center x)
    "train_x":   float(TRACK_X0 + TRAIN_REAR_OFFSET),
    "train_route": "A",
    "train_speed": 2.0,
    "running":   True,

    # Point 1 end-detection contacts (IN4=Normal, IN3=Reverse).
    "point_contacts": {
        "P1_NORMAL": True,
        "P1_REVERSE": False,
    },

    # Track faults force the corresponding Board 0 channel fail-safe LOW (0) at Node C.
    "track_faults": {"T1": False, "T2": False, "T3": False, "T4": False},
    "occupied": {"T1": False, "T2": False, "T3": False, "T4": False},

    # Fail-safe hardware channels: IN2 = not estop_pressed, IN1 = power_healthy.
    "estop_pressed": False,
    "power_healthy": True,

    # Signal aspects computed locally from the 8 Board 0 inputs.
    "signals": {"S1": "green", "S2": "green"},

    # Circuit state for the T1 channel (IN8 / D7) with fail-safe HIGH=clear polarity.
    "circuit": {
        "relay":   True,
        "opto":    False,
        "rc":      False,
        "schmitt": True,
        "gpio":    True,
    }
}
input_hitboxes = []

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

def draw_signal(surf, x, y, label, aspect):
    colors = {"red": RED, "yellow": YELLOW, "green": GREEN}
    pygame.draw.line(surf, RAIL_COL, (x, y - 20), (x, y - 73), 2)
    pygame.draw.rect(surf, PANEL, (x - 11, y - 83, 22, 50))
    pygame.draw.rect(surf, BORDER, (x - 11, y - 83, 22, 50), 1)
    for index, color_name in enumerate(("red", "yellow", "green")):
        lit = aspect == color_name
        color = colors[color_name] if lit else (55, 60, 66)
        pygame.draw.circle(surf, color, (x, y - 73 + index * 15), 5)
    draw_text(surf, label, x, y - 90, FONT_SM, TEXT_DIM, "center")

def draw_train_car(surf, x, y, locomotive=False):
    width = TRAIN_CAR_WIDTH
    height = TRAIN_CAR_HEIGHT
    body = pygame.Rect(x - width//2, y - height, width, height)
    body_color = TRAIN_BODY if locomotive else (28, 72, 112)
    pygame.draw.rect(surf, body_color, body, border_radius=3)
    if locomotive:
        cab = pygame.Rect(x + width//2 - 15, y - height + 3, 10, 9)
        pygame.draw.rect(surf, TRAIN_WIN, cab, border_radius=2)
        pygame.draw.rect(
            surf, YELLOW, (x + width//2 - 4, y - height + 11, 3, 3)
        )
    else:
        for window_index in range(3):
            wx = x - width//2 + 7 + window_index * 14
            pygame.draw.rect(
                surf, TRAIN_WIN, (wx, y - height + 4, 9, 7)
            )
    pygame.draw.circle(surf, SLEEPER, (x - width//2 + 10, y), 4)
    pygame.draw.circle(surf, SLEEPER, (x + width//2 - 10, y), 4)


def train_car_centers(head_x):
    return tuple(
        head_x - index * TRAIN_CAR_SPACING
        for index in range(TRAIN_CAR_COUNT)
    )


def train_y_at_x(x, route):
    if route == "A" or x <= P1_X:
        return MAIN_Y
    target_y = TRACK_B_Y if route == "B" else TRACK_C_Y
    progress = min(1.0, (x - P1_X) / (BRANCH_X - P1_X))
    return MAIN_Y + (target_y - MAIN_Y) * progress


def draw_train_consist(surf, head_x, route):
    for index, car_x in enumerate(train_car_centers(head_x)):
        if not TRACK_X0 <= car_x <= TRACK_X1:
            continue
        draw_train_car(
            surf,
            int(car_x),
            int(train_y_at_x(car_x, route)),
            locomotive=index == 0,
        )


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
def point_route(point="P1"):
    contacts = state["point_contacts"]
    normal = contacts[f"{point}_NORMAL"]
    reverse = contacts[f"{point}_REVERSE"]
    if normal and not reverse:
        return "normal"
    if reverse and not normal:
        return "reverse"
    return None


def set_point_position(position):
    contacts = state["point_contacts"]
    contacts["P1_NORMAL"] = position == "normal"
    contacts["P1_REVERSE"] = position == "reverse"


def point_status(point="P1"):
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


def board_channel_states():
    p1 = state["point_contacts"]
    return (
        state["power_healthy"],          # bit 0 -> IN1 (Power Healthy)
        not state["estop_pressed"],      # bit 1 -> IN2 (Emergency Stop NC)
        p1["P1_REVERSE"],                # bit 2 -> IN3 (P1 Reverse)
        p1["P1_NORMAL"],                 # bit 3 -> IN4 (P1 Normal)
        track_input_high("T4"),          # bit 4 -> IN5 (T4 Occupancy)
        track_input_high("T3"),          # bit 5 -> IN6 (T3 Occupancy)
        track_input_high("T2"),          # bit 6 -> IN7 (T2 Occupancy)
        track_input_high("T1"),          # bit 7 -> IN8 (T1 Occupancy)
    )


def channel_mask(channel_states):
    mask = 0
    for bit_index, active in enumerate(channel_states):
        if active:
            mask |= 1 << bit_index
    return mask


def format_payload(channel_states, seq):
    mask = channel_mask(channel_states)
    return {
        "bits": f"{mask:08b}",
        "mask": mask,
        "seq": seq,
    }


class MqttBridge:
    def __init__(
        self,
        broker=MQTT_BROKER,
        port=MQTT_PORT,
        topic=MQTT_TOPIC,
        heartbeat_s=MQTT_HEARTBEAT_S,
        auto_connect=True,
    ):
        self.broker = broker
        self.port = port
        self.topic = topic
        self.heartbeat_s = heartbeat_s
        self.connected = False
        self.status = "MQTT OFFLINE"
        self.last_mask = None
        self.last_sent_at = 0.0
        self.seq = 0
        self.loop_started = False

        client_id = f"railflags-sim-{int(time.time() * 1000) % 100000}"
        if hasattr(mqtt, "CallbackAPIVersion"):
            self.client = mqtt.Client(
                callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
                client_id=client_id,
            )
        else:
            self.client = mqtt.Client(client_id=client_id)

        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect

        if auto_connect:
            self.status = "MQTT CONNECTING"
            try:
                self.client.reconnect_delay_set(min_delay=1, max_delay=10)
                self.client.connect_async(self.broker, self.port, keepalive=30)
                self.client.loop_start()
                self.loop_started = True
            except Exception as error:
                print(f"MQTT connection setup failed: {error}")
                self.status = "MQTT OFFLINE"

    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        failed = getattr(reason_code, "is_failure", reason_code != 0)
        if not failed:
            self.connected = True
            self.status = "MQTT LINKED"
            self.last_mask = None
        else:
            self.connected = False
            self.status = "MQTT OFFLINE"

    def _on_disconnect(self, client, userdata, *args):
        self.connected = False
        self.status = "MQTT OFFLINE"

    def sync(self, channel_states):
        if not self.connected:
            return
        now = time.monotonic()
        mask = channel_mask(channel_states)
        if (
            mask == self.last_mask
            and (now - self.last_sent_at) < self.heartbeat_s
        ):
            return

        self.seq += 1
        payload = json.dumps(format_payload(channel_states, self.seq))
        try:
            self.client.publish(self.topic, payload, qos=0, retain=True)
            self.last_mask = mask
            self.last_sent_at = now
        except Exception as error:
            print(f"MQTT publish failed: {error}")

    def close(self):
        if self.loop_started:
            try:
                self.client.loop_stop()
            except Exception:
                pass
            self.loop_started = False
        try:
            self.client.disconnect()
        except Exception:
            pass


def update_occupancy():
    tx = state["train_x"]
    route = state["train_route"]
    occupied = state["occupied"]
    for track in occupied:
        occupied[track] = False

    train_start = tx - TRAIN_REAR_OFFSET
    train_end = tx + TRAIN_CAR_WIDTH / 2

    def overlaps(section_start, section_end):
        return train_start < section_end and train_end > section_start

    occupied["T1"] = overlaps(*SECTIONS["A"])
    occupied["T2"] = overlaps(P1_X, BRANCH_X)
    if route == "B":
        occupied["T3"] = overlaps(BRANCH_X, TRACK_X1)
    elif route == "C":
        occupied["T4"] = overlaps(BRANCH_X, TRACK_X1)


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
    t1_high = track_input_high("T1")
    c = state["circuit"]
    c["relay"]   = t1_high      # Field 5-24 V / track relay (IN8: HIGH when clear)
    c["opto"]    = not t1_high  # Node A (PC817 collector): Active-LOW
    c["rc"]      = not t1_high  # Node B (R5 4.7k / C1 0.1uF filter): Active-LOW
    c["schmitt"] = t1_high      # Node C (74HC14 output + LED1): Active-HIGH
    c["gpio"]    = t1_high      # 74HC165 D7 -> QH -> ESP32 GPIO27: Active-HIGH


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
    elif tx > TRACK_X1 + TRAIN_REAR_OFFSET:
        # Start the next pass at A; B and C themselves never rejoin.
        tx = TRACK_X0 + TRAIN_REAR_OFFSET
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

    def input_row(ch, name, high, toggle=None, neutral_low=False):
        nonlocal py
        if neutral_low:
            col_val = GREEN if high else (55, 60, 66)
            bg_val  = DARK_GREEN if high else BG
        else:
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

    # BOARD 0 (Reversed: IN8 down to IN1)
    section_title("BOARD 0 (Y0) — Reversed 8-Ch")
    for channel, track in (
        ("IN8", "T1"), ("IN7", "T2"), ("IN6", "T3"), ("IN5", "T4")
    ):
        input_row(
            channel, f"{track} Occupancy",
            track_input_high(track), ("track_fault", track)
        )
    input_row(
        "IN4", "P1 Normal",
        state["point_contacts"]["P1_NORMAL"],
        ("point_contact", "P1_NORMAL"), neutral_low=True
    )
    input_row(
        "IN3", "P1 Reverse",
        state["point_contacts"]["P1_REVERSE"],
        ("point_contact", "P1_REVERSE"), neutral_low=True
    )
    input_row(
        "IN2", "Emergency Stop (NC)",
        not state["estop_pressed"], ("estop", None)
    )
    input_row(
        "IN1", "Power Healthy",
        state["power_healthy"], ("power", None)
    )
    status, color = point_status("P1")
    draw_text(surf, f"P1: {status}", px + 35, py, FONT_SM, color)
    py += 16

    py += 6
    # CIRCUIT STATE
    section_title("CIRCUIT — T1 Channel (IN8 / D7)")
    c = state["circuit"]
    stages = [
        ("Field / Relay (5-24V)",    c["relay"]),
        ("PC817 Opto (Node A)",      c["opto"]),
        ("RC Filter (Node B)",       c["rc"]),
        ("74HC14 Schmitt (Node C)",  c["schmitt"]),
        ("74HC165 → ESP32 (GPIO27)", c["gpio"]),
    ]
    for name, on in stages:
        col = GREEN if on else RED
        lbl = "HIGH" if on else "LOW "
        pygame.draw.circle(surf, col, (px + 5, py + 6), 4)
        draw_text(surf, name, px + 15, py, FONT_SM, TEXT)
        draw_text(surf, lbl, WIDTH - 62, py, FONT_SM, col)
        py += 17
    draw_text(surf, "Node A/B: Active-LOW | C/165: HIGH", px, py,
              FONT_SM, TEXT_DIM)
    py += 18

    py += 10
    # CONTROLS HINT
    section_title("CONTROLS")
    hints = [
        "SPACE  Pause / Resume",
        "P      Toggle P1 Normal / Reverse",
        "E      Toggle Emergency Stop (IN2)",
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
        "IN8-5 HIGH=clear, LOW=occ/fault",
        "IN4/3 P1 Normal / Reverse",
        "IN2 E-stop NC: HIGH=OK, LOW=stop",
        "IN1 Power: HIGH=OK, LOW=failed",
        "S1/S2 computed locally (8-ch only)",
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
                position = (
                    "normal" if value.endswith("_NORMAL") else "reverse"
                )
                set_point_position(position)
        elif kind == "estop":
            state["estop_pressed"] = not state["estop_pressed"]
        elif kind == "power":
            state["power_healthy"] = not state["power_healthy"]
        return


def draw_equipment_panel(surf):
    panel = pygame.Rect(40, 425, 700, 370)
    pygame.draw.rect(surf, PANEL, panel, border_radius=5)
    pygame.draw.rect(surf, BORDER, panel, 1, border_radius=5)
    draw_text(surf, "FIELD EQUIPMENT — BOARD 0 (8-CH) LIVE STATUS",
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
    card(track_card, "TRACK INPUTS (IN8-IN5 / D7-D4)  |  FAIL-SAFE HIGH = CLEAR")
    for index, (ch, track) in enumerate(
            (("IN8", "T1"), ("IN7", "T2"), ("IN6", "T3"), ("IN5", "T4"))):
        x = 60 + index * 166
        high = track_input_high(track)
        train_present = state["occupied"][track]
        faulted = state["track_faults"][track]
        node_c_color = GREEN if high else RED
        status_label = (
            "OCCUPIED" if train_present
            else ("FAULT" if faulted else "CLEAR")
        )
        pygame.draw.rect(surf, (30, 36, 43), (x, 477, 154, 53), border_radius=3)
        pygame.draw.rect(surf, BORDER, (x, 477, 154, 53), 1, border_radius=3)
        draw_text(surf, f"{ch} {track}", x + 6, 480, FONT_SM, TEXT)
        led(x + 140, 486, True, node_c_color, 4)
        draw_text(surf, "STATUS", x + 6, 500, FONT_SM, TEXT_DIM)
        draw_text(surf, status_label, x + 68, 500, FONT_SM, node_c_color)
        draw_text(surf, "NODE C", x + 6, 514, FONT_SM, TEXT_DIM)
        draw_text(
            surf, "HIGH (1)" if high else "LOW (0)",
            x + 68, 514, FONT_SM, node_c_color
        )

    point_card = pygame.Rect(50, 548, 330, 93)
    card(point_card, "POINT P1 & SAFETY (IN4-IN1 / D3-D0)")
    draw_text(surf, "P1", 60, 576, FONT_SM, TEXT)
    for label, key, ox in (
            ("IN4 N", "P1_NORMAL", 92), ("IN3 R", "P1_REVERSE", 212)):
        high = state["point_contacts"][key]
        draw_text(surf, label, ox, 576, FONT_SM, TEXT_DIM)
        led(ox + 48, 583, high)
        draw_text(
            surf, "CLOSED" if high else "OPEN",
            ox + 58, 576, FONT_SM, GREEN if high else TEXT_DIM
        )

    estop_ok = not state["estop_pressed"]
    pwr_ok = state["power_healthy"]
    draw_text(surf, "IN2 E-STOP", 60, 608, FONT_SM, TEXT_DIM)
    led(146, 615, True, GREEN if estop_ok else RED)
    draw_text(
        surf, "CLOSED" if estop_ok else "PRESSED",
        155, 608, FONT_SM, GREEN if estop_ok else RED
    )
    draw_text(surf, "IN1 PWR", 222, 608, FONT_SM, TEXT_DIM)
    led(285, 615, True, GREEN if pwr_ok else RED)
    draw_text(
        surf, "OK" if pwr_ok else "FAIL",
        294, 608, FONT_SM, GREEN if pwr_ok else RED
    )

    output_card = pygame.Rect(390, 548, 340, 93)
    card(output_card, "LOCAL INTERLOCKING OUTPUTS")
    aspect_colors = {"red": RED, "yellow": YELLOW, "green": GREEN}
    for index, signal in enumerate(("S1", "S2")):
        aspect = state["signals"][signal]
        sig_color = aspect_colors[aspect]
        bx = 402 + index * 108
        pygame.draw.rect(surf, (30, 36, 43), (bx, 574, 100, 38), border_radius=3)
        pygame.draw.rect(surf, BORDER, (bx, 574, 100, 38), 1, border_radius=3)
        led(bx + 12, 593, True, sig_color, 5)
        draw_text(surf, signal, bx + 24, 578, FONT_SM, TEXT)
        draw_text(surf, aspect.upper(), bx + 24, 594, FONT_SM, sig_color)

    route_p1 = point_route("P1")
    route_label = (
        "NORMAL->B" if route_p1 == "normal"
        else ("REV->C" if route_p1 == "reverse" else "UNKNOWN")
    )
    route_color = GREEN if route_p1 is not None else YELLOW
    pygame.draw.rect(surf, (30, 36, 43), (618, 574, 102, 38), border_radius=3)
    pygame.draw.rect(surf, BORDER, (618, 574, 102, 38), 1, border_radius=3)
    draw_text(surf, "P1 ROUTE", 625, 578, FONT_SM, TEXT_DIM)
    draw_text(surf, route_label, 625, 594, FONT_SM, route_color)
    draw_text(surf, "Computed locally from IN8-IN1",
              402, 620, FONT_SM, TEXT_DIM)

    bus_card = pygame.Rect(50, 649, 680, 135)
    card(bus_card, "BOARD 0 BUS — 74HC138 (Y0) + 74HC165 (8-BIT)")
    draw_text(
        surf,
        "74HC138 ADDR=000 (A0=GPIO4, A1=GPIO5, A2=GPIO13) -> Y0 Latch",
        62, 672, FONT_SM, TEXT_DIM
    )
    draw_text(
        surf,
        "74HC165 D0-D7 -> QH=GPIO27 | CLK=GPIO14 | 2 ms Debounce",
        62, 689, FONT_SM, TEXT_DIM
    )

    channels = board_channel_states()
    for col, bit_index in enumerate(range(7, -1, -1)):
        active = channels[bit_index]
        bx = 62 + col * 82
        pygame.draw.rect(surf, (30, 36, 43), (bx, 710, 76, 40), border_radius=3)
        pygame.draw.rect(surf, BORDER, (bx, 710, 76, 40), 1, border_radius=3)
        draw_text(surf, f"IN{bit_index + 1}/D{bit_index}",
                  bx + 6, 714, FONT_SM, TEXT_DIM)
        if bit_index in (2, 3):
            bit_color = GREEN if active else TEXT_DIM
        else:
            bit_color = GREEN if active else RED
        draw_text(surf, "1 HIGH" if active else "0 LOW",
                  bx + 6, 730, FONT_SM, bit_color)

    mask = channel_mask(channels)
    bits_msb = f"{mask:08b}"
    draw_text(surf, f"MASK: 0x{mask:02X} ({mask})", 62, 759, FONT_SM, TEXT)
    draw_text(surf, f"BITS: {bits_msb}", 215, 759, FONT_SM, TEXT_DIM)
    draw_text(surf, f"MQTT: {MQTT_TOPIC}", 355, 759, FONT_SM, TEXT_DIM)


# ─── DRAW TRACK ──────────────────────────────────────────────────────────────
def draw_track(surf, mqtt_status):
    surf.fill(BG)

    # Header
    pygame.draw.rect(surf, PANEL, (0, 0, WIDTH, 40))
    pygame.draw.line(surf, BORDER, (0, 40), (WIDTH, 40), 1)
    draw_text(surf, "RAILFLAGS — INTERLOCKING SIMULATION",
              20, 12, FONT_LG, TEXT_DIM)

    now = time.strftime("%H:%M:%S")
    draw_text(surf, now, PANEL_X - 80, 12, FONT_MD, TEXT_DIM)
    link_color = {
        "MQTT LINKED": GREEN,
        "MQTT CONNECTING": YELLOW,
    }.get(mqtt_status, RED)
    draw_text(surf, mqtt_status, PANEL_X - 225, 12, FONT_SM, link_color)

    # Speed indicator
    draw_text(surf, f"SPD:{state['train_speed']:.0f}", 20, 50, FONT_SM, TEXT_DIM)

    # E-STOP / POWER indicator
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
    draw_signal(surf, P1_X - 60, MAIN_Y, "S1", state["signals"]["S1"])
    draw_signal(surf, BRANCH_X + 90, MAIN_Y, "S2", state["signals"]["S2"])

    # ── TRAIN ──
    draw_train_consist(
        surf, state["train_x"], state["train_route"]
    )

    # ── FIELD DEVICES ──
    draw_equipment_panel(surf)

    # ── PANEL ──
    draw_panel(surf)


# ─── MAIN LOOP ───────────────────────────────────────────────────────────────
def main():
    running = True
    mqtt_bridge = MqttBridge()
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
                elif event.key == pygame.K_p:
                    if state["estop_pressed"] or not state["power_healthy"]:
                        continue
                    target = (
                        "reverse"
                        if point_route("P1") == "normal" else "normal"
                    )
                    set_point_position(target)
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
        mqtt_bridge.sync(board_channel_states())
        draw_track(screen, mqtt_bridge.status)
        pygame.display.flip()
        clock_fps.tick(60)

    mqtt_bridge.close()
    pygame.quit()
    sys.exit()


if __name__ == "__main__":
    main()
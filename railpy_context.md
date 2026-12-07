# Task Context: Refactor `rail.py` to Match Reversed 8-Channel Physical Input Board + MQTT Bridge

## 1. Objective
Update `rail.py` to strictly match the physical **8-channel isolated input board (Board 0)** with **reversed channel assignments** (`IN8` down to `IN1`, moving the channel with a non-working status LED to `IN1`), and publish live 8-channel states over **MQTT (`broker.hivemq.com`, `retain=True`)** instead of the local Wokwi RFC2217 serial bridge.

---

## 2. Exact 8-Channel Input Specification (Reversed Mapping, Fail-Safe Polarity)
All 8 channels use fail-safe logic: **`HIGH (1)` = Clear / Confirmed / Healthy**, **`LOW (0)` = Occupied / Not Confirmed / Pressed / Failed**.
Bit index `i` maps directly to hardware pin `D{i}` (`IN{i+1}`) on the `74HC165`.

| Channel | Bit Index (`74HC165`) | Input | `HIGH (1)` | `LOW (0)` | `rail.py` Boolean Expression |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`IN8`** | `7` (MSB, `D7`) | `T1` Occupancy (Approach A) | Clear | Occupied | `track_input_high("T1")` |
| **`IN7`** | `6` (`D6`) | `T2` Occupancy (Turnout Throat) | Clear | Occupied | `track_input_high("T2")` |
| **`IN6`** | `5` (`D5`) | `T3` Occupancy (Branch B) | Clear | Occupied | `track_input_high("T3")` |
| **`IN5`** | `4` (`D4`) | `T4` Occupancy (Branch C) | Clear | Occupied | `track_input_high("T4")` |
| **`IN4`** | `3` (`D3`) | `P1` Normal | Blade confirmed Normal | Not in Normal | `state["point_contacts"]["P1_NORMAL"]` |
| **`IN3`** | `2` (`D2`) | `P1` Reverse | Blade confirmed Reverse | Not in Reverse | `state["point_contacts"]["P1_REVERSE"]` |
| **`IN2`** | `1` (`D1`) | Emergency Stop (NC) | Not pressed | Pressed | `not state["estop_pressed"]` |
| **`IN1`** | `0` (LSB, `D0`) | Power Healthy | Field power OK | Power failed | `state["power_healthy"]` |

---

## 3. Required Changes in `rail.py`

### A. Remove Wokwi Serial Bridge, `P2`, and Board 2 Inputs
- Remove `import serial` and the entire `WokwiBridge` class (`rfc2217://localhost:4000`).
- Remove `P2_NORMAL` and `P2_REVERSE` from `state["point_contacts"]`.
- Simplify `set_point_position()` to toggle only `P1` (`P1_NORMAL` / `P1_REVERSE`).
- Remove the `Q` hotkey (`pygame.K_q`) from `main()` and the controls hint list.
- Remove Board 2 signal lamp-proving inputs (`state["lamp_failures"]`, `signal_feedback_high()`, and the `lamp_failure` click handler). Keep `S1` and `S2` on the track canvas as interlocking **outputs** computed by `update_signals()`, and update `draw_signal()` so it no longer takes `failed_lamps`.

### B. Replace `wokwi_channel_states()` with 8-Channel Helper (LSB `IN1` to MSB `IN8`)
- Rename to `board_channel_states()` and return an 8-tuple ordered by bit index `0` (`IN1`) through `7` (`IN8`) so `mask` matches the `74HC165` hardware byte directly:
  ```python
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
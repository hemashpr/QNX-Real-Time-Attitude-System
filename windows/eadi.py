"""
QNX EADI dashboard with integrated keyboard sensor test mode.

Install:
    py -m pip install pygame

Run:
    py eadi_dashboard.py

F1 toggles input source:
    KEYBOARD TEST (default) or TCP telemetry.

Keyboard test controls:
    W / S   Pitch nose-up / nose-down rate
    A / D   Roll right / left rate
    SPACE   Apply forward linear acceleration disturbance
    R       Reset simulated attitude
    ESC     Exit

TCP packet:
    seq,mono_ns,pitch,roll,pitch_rate,roll_rate,yaw_rate

Keyboard test mode generates synthetic accelerometer and gyro signals,
runs a simple complementary attitude estimator, and feeds the same display
variables as the TCP receiver. It does not emulate QNX scheduling or physical
MPU6500/I2C behaviour.
"""
import math
import csv
from datetime import datetime, timezone
from pathlib import Path
import socket
import threading
import time
import pygame

W, H = 1360, 900
FPS = 60
HOST, PORT = "0.0.0.0", 8080
BLACK = (0, 0, 0)
SKY = (0, 115, 245)
GROUND = (135, 67, 22)
WHITE = (245, 245, 245)
YELLOW = (255, 232, 0)
GREY = (175, 175, 175)
RED = (255, 70, 60)
GREEN = (70, 220, 145)
CYAN = (90, 205, 225)

TIMEOUT = 0.60
DEADBAND = 1.5

# Keyboard test model
TEST_MODE_STARTS_ENABLED = True
TEST_PITCH_RATE_DPS = 35.0
TEST_ROLL_RATE_DPS = 55.0
TEST_LINEAR_ACCEL_G = 1.5
ACCEL_GATE_G = 0.15
COMPLEMENTARY_TAU = 0.50

lock = threading.Lock()
data = {
    "seq": 0, "pitch": 0.0, "roll": 0.0, "pr": 0.0, "rr": 0.0,
    "arrival": 0.0, "valid": False, "listen": True, "proto": "--",
    "rx": 0, "reject": 0, "seq_gaps": 0, "last_seq": None,
    "host_rx_hz": 0.0, "rx_jit_ms": 0.0
}


def receiver():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        srv.bind((HOST, PORT))
        srv.listen(2)
        print(f"[EADI] Listening on {HOST}:{PORT}")
    except OSError as exc:
        print("Cannot listen on TCP 8080:", exc)
        with lock:
            data["listen"] = False
        return

    while True:
        try:
            conn, addr = srv.accept()
            print("[EADI] TCP client connected:", addr)
            conn.settimeout(1.0)
            buf = b""
            previous_arrival = None
            intervals = []
            with lock:
                data["valid"] = False

            while True:
                try:
                    chunk = conn.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                buf += chunk
                if len(buf) > 16384:
                    buf = buf[-4096:]

                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    try:
                        fields = line.decode("ascii").strip().split(",")
                        if len(fields) != 7:
                            with lock:
                                data["reject"] += 1
                            continue
                        seq = int(fields[0])
                        pitch, roll, pr, rr, yr = map(float, fields[2:7])
                        vals = (pitch, roll, pr, rr, yr)
                        if not all(math.isfinite(v) for v in vals):
                            with lock:
                                data["reject"] += 1
                            continue
                        if (abs(pitch) > 90 or abs(roll) > 180
                                or any(abs(v) > 1500 for v in vals[2:])):
                            with lock:
                                data["reject"] += 1
                            continue

                        now = time.monotonic()
                        if previous_arrival is not None:
                            intervals.append(now - previous_arrival)
                            intervals = intervals[-100:]
                        previous_arrival = now
                        hz = (1.0 / (sum(intervals) / len(intervals))
                              if intervals and sum(intervals) > 0 else 0.0)
                        if len(intervals) > 1:
                            mean_i = sum(intervals) / len(intervals)
                            variance = sum((v - mean_i) ** 2 for v in intervals) / len(intervals)
                            jitter_ms = math.sqrt(variance) * 1000.0
                        else:
                            jitter_ms = 0.0

                        with lock:
                            old_seq = data["last_seq"]
                            if old_seq is not None and seq > old_seq + 1:
                                data["seq_gaps"] += seq - old_seq - 1
                            data.update(
                                seq=seq, pitch=pitch, roll=roll, pr=pr, rr=rr,
                                arrival=now, valid=True, proto="7F",
                                rx=data["rx"] + 1, last_seq=seq,
                                host_rx_hz=hz, rx_jit_ms=jitter_ms
                            )
                    except (ValueError, UnicodeDecodeError):
                        with lock:
                            data["reject"] += 1

            conn.close()
            print("[EADI] TCP client disconnected; awaiting reconnect.")
            with lock:
                data["valid"] = False
        except OSError as exc:
            print("[EADI] Receiver error:", exc)
            time.sleep(0.5)


def smooth(current, target, dt, tau=0.075):
    return current + (target - current) * (1.0 - math.exp(-max(0.0, dt) / tau))


def draw_rate_tape(screen, x, cy, value, title, font, small, side):
    top, bottom = cy - 205, cy + 205
    half, scale = 42, 1.95
    pygame.draw.rect(screen, WHITE, (x - half, top, 2 * half, bottom - top), 2)
    for tick in range(-100, 101, 5):
        yy = int(cy - tick * scale)
        major = tick % 10 == 0
        length = 17 if major else 8
        if side == "left":
            a, b = x - 2, x - 2 - length
            tx = x - half - 10
        else:
            a, b = x + 2, x + 2 + length
            tx = x + half + 10
        pygame.draw.line(screen, WHITE, (a, yy), (b, yy), 2 if major else 1)
        if major:
            label = small.render(f"{tick:+d}" if tick else "0", True, WHITE)
            pos = ((tx - label.get_width(), yy - label.get_height() // 2)
                   if side == "left" else (tx, yy - label.get_height() // 2))
            screen.blit(label, pos)

    title_surf = font.render(title, True, WHITE)
    screen.blit(title_surf, title_surf.get_rect(center=(x, top - 28)))
    v = max(-100.0, min(100.0, value))
    yy = max(top + 3, min(bottom - 3, int(cy - v * scale)))
    pygame.draw.line(screen, YELLOW, (x - half, yy), (x + half, yy), 2)
    box = pygame.Rect(x - 39, cy - 19, 78, 38)
    pygame.draw.rect(screen, BLACK, box)
    pygame.draw.rect(screen, WHITE, box, 2)
    label = small.render(f"{v:+05.1f}", True, WHITE)
    screen.blit(label, label.get_rect(center=box.center))


def draw_horizon(screen, cx, cy, radius, pitch, roll, font_ladder):
    diameter = radius * 2
    big = diameter * 3
    centre = big // 2
    scale = 5.2
    horizon_y = int(centre + pitch * scale)
    plane = pygame.Surface((big, big))

    if horizon_y <= 0:
        plane.fill(GROUND)
    elif horizon_y >= big:
        plane.fill(SKY)
    else:
        plane.fill(SKY)
        pygame.draw.rect(plane, GROUND, (0, horizon_y, big, big - horizon_y))
        pygame.draw.line(plane, WHITE, (0, horizon_y), (big, horizon_y), 4)

    # Extended pitch ladder to +/-90 degrees, clipped by the horizon circle.
    for deg in range(-90, 91, 5):
        if deg == 0:
            continue
        y = int(horizon_y - deg * scale)
        if not 0 <= y < big:
            continue
        major = deg % 10 == 0
        half = 64 if major else 28
        colour = WHITE if deg > 0 else GREY
        pygame.draw.line(plane, colour, (centre - half, y), (centre - 16, y), 2)
        pygame.draw.line(plane, colour, (centre + 16, y), (centre + half, y), 2)
        if major:
            label = font_ladder.render(str(abs(deg)), True, colour)
            plane.blit(label, (centre - half - label.get_width() - 7,
                               y - label.get_height() // 2))
            plane.blit(label, (centre + half + 7, y - label.get_height() // 2))

    rotated = pygame.transform.rotate(plane, roll)
    crop = pygame.Surface((diameter, diameter), pygame.SRCALPHA)
    crop.blit(rotated, rotated.get_rect(center=(radius, radius)))
    mask = pygame.Surface((diameter, diameter), pygame.SRCALPHA)
    pygame.draw.circle(mask, (255, 255, 255, 255), (radius, radius), radius)
    crop.blit(mask, (0, 0), special_flags=pygame.BLEND_RGBA_MULT)
    screen.blit(crop, (cx - radius, cy - radius))
    pygame.draw.circle(screen, WHITE, (cx, cy), radius, 4)

    arc = pygame.Rect(cx - radius + 65, cy - radius + 65,
                      2 * (radius - 65), 2 * (radius - 65))
    pygame.draw.arc(screen, WHITE, arc, math.radians(42), math.radians(138), 2)
    for mark in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
        angle = math.radians(90 - mark)
        r1 = radius - 68
        r2 = r1 - (14 if mark % 30 == 0 else 8)
        pygame.draw.line(
            screen, WHITE,
            (cx + math.cos(angle) * r1, cy - math.sin(angle) * r1),
            (cx + math.cos(angle) * r2, cy - math.sin(angle) * r2), 2
        )
    angle = math.radians(90 - roll)
    px = cx + math.cos(angle) * (radius - 68)
    py = cy - math.sin(angle) * (radius - 68)
    pygame.draw.polygon(screen, YELLOW, [
        (px, py),
        (px - 8 * math.cos(angle - 0.45), py + 8 * math.sin(angle - 0.45)),
        (px - 8 * math.cos(angle + 0.45), py + 8 * math.sin(angle + 0.45))
    ])

    # Fixed aircraft symbol.
    pygame.draw.line(screen, BLACK, (cx - 84, cy), (cx - 22, cy), 7)
    pygame.draw.line(screen, BLACK, (cx + 22, cy), (cx + 84, cy), 7)
    pygame.draw.line(screen, BLACK, (cx - 22, cy), (cx, cy + 22), 7)
    pygame.draw.line(screen, BLACK, (cx + 22, cy), (cx, cy + 22), 7)
    pygame.draw.line(screen, BLACK, (cx, cy + 22), (cx, cy + 44), 7)
    pygame.draw.line(screen, WHITE, (cx - 84, cy), (cx - 22, cy), 3)
    pygame.draw.line(screen, WHITE, (cx + 22, cy), (cx + 84, cy), 3)
    pygame.draw.line(screen, WHITE, (cx - 22, cy), (cx, cy + 22), 3)
    pygame.draw.line(screen, WHITE, (cx + 22, cy), (cx, cy + 22), 3)
    pygame.draw.line(screen, WHITE, (cx, cy + 22), (cx, cy + 44), 3)


def keyboard_sensor_step(state, keys, dt):
    """Synthetic 6-axis IMU + complementary attitude estimate."""
    pitch_rate = (TEST_PITCH_RATE_DPS if keys[pygame.K_w] else 0.0) - (
        TEST_PITCH_RATE_DPS if keys[pygame.K_s] else 0.0
    )
    roll_rate = (TEST_ROLL_RATE_DPS if keys[pygame.K_d] else 0.0) - (
        TEST_ROLL_RATE_DPS if keys[pygame.K_a] else 0.0
    )
    linear_accel_g = TEST_LINEAR_ACCEL_G if keys[pygame.K_SPACE] else 0.0

    # Integrate gyro rates.
    pitch = state["pitch"] + pitch_rate * dt
    roll = state["roll"] + roll_rate * dt
    pitch = max(-89.0, min(89.0, pitch))
    roll = max(-180.0, min(180.0, roll))

    # Synthetic accelerometer: gravity projected into body axes plus forward
    # translational acceleration. Units are g. SPACE deliberately disturbs ax.
    phi = math.radians(roll)
    theta = math.radians(pitch)
    ax = -math.sin(theta) + linear_accel_g
    ay = math.sin(phi) * math.cos(theta)
    az = math.cos(phi) * math.cos(theta)
    accel_norm = math.sqrt(ax * ax + ay * ay + az * az)

    # Reject gravity correction when acceleration magnitude is inconsistent
    # with 1 g. This prevents SPACE translation being interpreted as tilt.
    accel_rejected = abs(accel_norm - 1.0) > ACCEL_GATE_G
    if not accel_rejected:
        accel_pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
        accel_roll = math.degrees(math.atan2(ay, az))
        alpha = math.exp(-dt / COMPLEMENTARY_TAU)
        pitch = alpha * pitch + (1.0 - alpha) * accel_pitch
        roll = alpha * roll + (1.0 - alpha) * accel_roll

    state.update(pitch=pitch, roll=roll, pr=pitch_rate, rr=roll_rate,
                 accel_norm=accel_norm, accel_rejected=accel_rejected,
                 linear_accel=linear_accel_g)
    return state


def main():
    pygame.init()
    screen = pygame.display.set_mode((W, H), pygame.RESIZABLE)
    pygame.display.set_caption("QNX EADI | MPU6500")
    clock = pygame.time.Clock()

    titlefont = pygame.font.SysFont("consolas", 20, bold=True)
    ratefont = pygame.font.SysFont("consolas", 17, bold=True)
    small = pygame.font.SysFont("consolas", 15, bold=True)
    ladder = pygame.font.SysFont("consolas", 17, bold=True)
    anglefont = pygame.font.SysFont("consolas", 20, bold=True)
    statusfont = pygame.font.SysFont("consolas", 18, bold=True)

    threading.Thread(target=receiver, daemon=True).start()

    test_mode = TEST_MODE_STARTS_ENABLED
    test_state = {
        "pitch": 0.0, "roll": 0.0, "pr": 0.0, "rr": 0.0,
        "accel_norm": 1.0, "accel_rejected": False, "linear_accel": 0.0
    }
    target = {"p": 0.0, "r": 0.0, "pr": 0.0, "rr": 0.0}
    shown = target.copy()
    run = True
    csv_file = None
    csv_writer = None
    csv_start_mono = None
    csv_path = None
    csv_button = pygame.Rect(W - 190, 25, 165, 38)

    while run:
        dt = min(clock.tick(FPS) / 1000.0, 0.05)
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                run = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    run = False
                elif event.key == pygame.K_F1:
                    test_mode = not test_mode
                    with lock:
                        data["valid"] = False
                elif event.key == pygame.K_r and test_mode:
                    test_state.update(pitch=0.0, roll=0.0, pr=0.0, rr=0.0,
                                     accel_norm=1.0, accel_rejected=False,
                                     linear_accel=0.0)
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                if csv_button.collidepoint(event.pos):
                    if csv_writer is None:
                        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                        csv_path = Path.cwd() / f"EADI_attitude_{stamp}.csv"
                        csv_file = csv_path.open("w", newline="", encoding="utf-8")
                        csv_writer = csv.writer(csv_file)
                        csv_writer.writerow([
                            "timestamp_utc", "elapsed_s", "input_mode",
                            "pitch_deg", "roll_deg",
                            "pitch_rate_deg_s", "roll_rate_deg_s",
                            "linear_accel_g"
                        ])
                        csv_start_mono = time.monotonic()
                        csv_file.flush()
                        print(f"[EADI] CSV recording started: {csv_path}")
                    else:
                        csv_file.flush()
                        csv_file.close()
                        print(f"[EADI] CSV recording saved: {csv_path}")
                        csv_file = csv_writer = None
                        csv_start_mono = None

        keys = pygame.key.get_pressed()
        if test_mode:
            keyboard_sensor_step(test_state, keys, dt)
            target.update(p=test_state["pitch"], r=test_state["roll"],
                          pr=test_state["pr"], rr=test_state["rr"])
            fresh = True
        else:
            with lock:
                sample = dict(data)
            fresh = sample["valid"] and time.monotonic() - sample["arrival"] <= TIMEOUT
            if fresh:
                target.update(p=sample["pitch"], r=sample["roll"],
                              pr=sample["pr"], rr=sample["rr"])

        for key in shown:
            shown[key] = smooth(shown[key], target[key], dt)

        # Log the same frame's attitude/rates, so samples track keyboard input
        # at the dashboard update rate (nominally 60 Hz).
        if csv_writer is not None:
            elapsed = time.monotonic() - csv_start_mono
            csv_writer.writerow([
                datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                f"{elapsed:.6f}",
                "KEYBOARD" if test_mode else "TCP",
                f"{target['p']:.4f}", f"{target['r']:.4f}",
                f"{target['pr']:.4f}", f"{target['rr']:.4f}",
                f"{test_state['linear_accel']:.3f}" if test_mode else ""
            ])
            csv_file.flush()

        screen.fill(BLACK)
        width, height = screen.get_size()
        cx, cy = width // 2, height // 2 - 8
        radius = max(180, min(300, int(min(width * 0.29, height * 0.36))))

        heading = titlefont.render("QNX EADI", True, WHITE)
        screen.blit(heading, heading.get_rect(center=(cx, 40)))

        # CSV control remains separate from the attitude symbology.
        csv_button = pygame.Rect(width - 190, 25, 165, 38)
        button_colour = RED if csv_writer is not None else GREEN
        pygame.draw.rect(screen, BLACK, csv_button, border_radius=5)
        pygame.draw.rect(screen, button_colour, csv_button, 2, border_radius=5)
        button_label = "STOP & SAVE CSV" if csv_writer is not None else "START CSV"
        button_surf = small.render(button_label, True, button_colour)
        screen.blit(button_surf, button_surf.get_rect(center=csv_button.center))

        # Compact input-source indicator; no HIL label.
        mode_text = "KEYBOARD TEST" if test_mode else "TCP INPUT"
        mode_colour = YELLOW if test_mode else GREEN
        mode_surf = small.render(mode_text, True, mode_colour)
        screen.blit(mode_surf, mode_surf.get_rect(center=(cx, 78)))

        draw_rate_tape(screen, max(90, cx - radius - 175), cy,
                       shown["pr"], "P (°/s)", ratefont, small, "left")
        draw_rate_tape(screen, min(width - 90, cx + radius + 175), cy,
                       shown["rr"], "R (°/s)", ratefont, small, "right")
        draw_horizon(screen, cx, cy, radius, shown["p"], shown["r"], ladder)

        angle_y = min(height - 65, cy + radius + 35)
        pitch_text = anglefont.render(f"PITCH {shown['p']:+.1f}°", True, WHITE)
        roll_text = anglefont.render(f"ROLL {shown['r']:+.1f}°", True, WHITE)
        screen.blit(pitch_text, (cx - 190, angle_y))
        screen.blit(roll_text, (cx + 15, angle_y))

        indications = []
        if fresh:
            if shown["p"] > DEADBAND:
                indications.append("NOSE UP")
            elif shown["p"] < -DEADBAND:
                indications.append("NOSE DOWN")
            if shown["r"] > DEADBAND:
                indications.append("BANKING RIGHT")
            elif shown["r"] < -DEADBAND:
                indications.append("BANKING LEFT")
        if indications:
            cue = statusfont.render("   ".join(indications), True, YELLOW)
            screen.blit(cue, cue.get_rect(center=(cx, height - 24)))

        if not fresh:
            invalid = titlefont.render("DATA INVALID", True, RED)
            screen.blit(invalid, invalid.get_rect(center=(cx, height - 55)))

        # Show acceleration-test state only while the key is held.
        if test_mode and test_state["linear_accel"] > 0:
            accel_note = small.render("LINEAR ACCELERATION TEST", True, YELLOW)
            screen.blit(accel_note, accel_note.get_rect(center=(cx, height - 54)))

        if test_mode:
            controls = "W/S PITCH   A/D ROLL   SPACE LINEAR ACCEL   R RESET   F1 TCP"
            control_surf = small.render(controls, True, GREY)
            screen.blit(control_surf, control_surf.get_rect(center=(cx, height - 5)))

        pygame.display.flip()

    if csv_file is not None:
        csv_file.flush()
        csv_file.close()
        print(f"[EADI] CSV recording saved on exit: {csv_path}")
    pygame.quit()


if __name__ == "__main__":
    main()
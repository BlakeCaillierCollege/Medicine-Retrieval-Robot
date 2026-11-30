"""Plot PID telemetry streamed by the robot's /PID/get endpoint."""

import argparse
import csv
import struct
import sys
import time
from datetime import datetime
from itertools import product
from pathlib import Path
from queue import Empty, Queue
from statistics import mean
from threading import Event, Thread

import requests

from graph import Graph


ESP_BASE_URL = "http://192.168.4.1"
SAMPLE_FORMAT = "<IBhhh"  # tick, motor ID, error, derivative, integral
SAMPLE_SIZE = struct.calcsize(SAMPLE_FORMAT)
TICKS_PER_SECOND = 100  # CONFIG_FREERTOS_HZ in sdkconfig.esp32dev
UPDATE_MS = 100
WINDOW_SECONDS = 30
POLL_SECONDS = 0.1

session = requests.Session()
session.trust_env = False  # The robot AP is a direct connection, even if Windows has a proxy.
graph = Graph("Live PID Data", window_seconds=WINDOW_SECONDS, ylabel="Several")
graph.add_line("Left motor error", color="#a855f7")
# graph.add_line("Left motor derivative", color="#22c55e")
graph.add_line("Left motor integral", color="#38bdf8")
graph.add_line("Right motor error", color="#f59e0b")
# graph.add_line("Right motor derivative", color="#ef4444")
graph.add_line("Right motor integral", color="#8b5cf6")


last_tick = None
elapsed_ticks = 0
payloads = Queue()
stop_polling = Event()


def fetch_pid():
    while not stop_polling.is_set():
        try:
            response = session.get(f"{ESP_BASE_URL}/PID/get", timeout=1)
            response.raise_for_status()
            payloads.put(response.content)
        except requests.RequestException as exc:
            print(f"PID telemetry: {exc}", file=sys.stderr)
        stop_polling.wait(POLL_SECONDS)


def poll_pid():
    global last_tick, elapsed_ticks
    try:
        while True:
            try:
                payload = payloads.get_nowait()
            except Empty:
                break
            if len(payload) % SAMPLE_SIZE:
                raise ValueError(f"Incomplete PID sample: {len(payload)} bytes")
            for tick, motor_id, error, derivative, integral in struct.iter_unpack(
                SAMPLE_FORMAT, payload
            ):
                if last_tick is not None:
                    elapsed_ticks += (tick - last_tick) & 0xFFFFFFFF
                last_tick = tick
                if motor_id not in (0, 1):
                    raise ValueError(f"Unknown motor ID: {motor_id}")
                name = "Left" if motor_id == 0 else "Right"
                graph.add_sample(
                    elapsed_ticks / TICKS_PER_SECOND,
                    {
                        f"{name} motor error": error / 1000.0,
                        f"{name} motor integral": integral / 1000.0,
                    },
                )
    except ValueError as exc:
        print(f"PID telemetry: {exc}", file=sys.stderr)


def read_pid_samples():
    response = session.get(f"{ESP_BASE_URL}/PID/get", timeout=1)
    response.raise_for_status()
    if len(response.content) % SAMPLE_SIZE:
        raise ValueError(f"Incomplete PID sample: {len(response.content)} bytes")
    return list(struct.iter_unpack(SAMPLE_FORMAT, response.content))


def tune_command(motor_id, gains, target):
    kp, ki, kd = gains
    body = f"{motor_id},{kp:.4f},{ki:.4f},{kd:.4f},{target:.4f}"
    response = session.post(f"{ESP_BASE_URL}/PID/tune", data=body, timeout=1)
    response.raise_for_status()


def stop_tuning():
    session.post(f"{ESP_BASE_URL}/PID/tune/stop", timeout=1).raise_for_status()


def run_step_trial(motor_id, gains, target, duration):
    stop_tuning()
    time.sleep(0.7)
    read_pid_samples()  # Discard the previous trial's samples.
    samples = []
    start = time.monotonic()
    next_command = start
    try:
        while time.monotonic() - start < duration:
            now = time.monotonic()
            if now >= next_command:
                tune_command(motor_id, gains, target)
                next_command = now + 0.2
            samples.extend(read_pid_samples())
            time.sleep(0.04)
        samples.extend(read_pid_samples())
    finally:
        stop_tuning()
    return samples


def evaluate_step_trial(samples, motor_id, target, duration):
    selected = [(tick, error / 1000.0) for tick, side, error, _, _ in samples
                if side == motor_id]
    if len(selected) < duration * 25:
        return None, f"only {len(selected)} samples received"
    first_tick = selected[0][0]
    times = [((tick - first_tick) & 0xFFFFFFFF) / TICKS_PER_SECOND
             for tick, _ in selected]
    if times[-1] < duration * 0.75:
        return None, f"samples cover only {times[-1]:.2f}s"
    errors = [error for _, error in selected]
    tolerance = max(0.02, target * 0.1)
    # Average absolute error over 0.4 s to filter encoder quantization noise.
    window = max(3, int(0.4 * len(selected) / times[-1]))
    rolling_error = [mean(abs(error) for error in errors[max(0, i - window + 1):i + 1])
                     for i in range(len(errors))]
    outside = [i for i, error in enumerate(rolling_error) if error > tolerance]
    settled_index = outside[-1] + 1 if outside else 0
    overshoot = max(0.0, -min(errors))
    if overshoot > target * 0.25:
        return None, f"overshoot {overshoot:.3f} m/s exceeds 25% of target"
    tail_error = mean(abs(error) for t, error in zip(times, errors)
                      if t >= times[-1] - 0.5)
    if settled_index >= len(times) or times[-1] - times[settled_index] < 0.5:
        peak_speed = target - min(errors)
        return None, (f"tail error {tail_error:.3f} m/s, peak speed "
                      f"{peak_speed:.3f} m/s; outside +/-{tolerance:.3f} m/s band")
    return (times[settled_index], overshoot, tail_error), "settled"


def score_step_trial(samples, motor_id, target, duration):
    return evaluate_step_trial(samples, motor_id, target, duration)[0]


def autotune(motors=(0, 1), target=0.2, duration=3.0, repeats=2):
    """Run bounded PI/PID step trials and report the best tested gains."""
    if not 0 < target <= 0.25 or duration < 2 or repeats < 1:
        raise ValueError("Use 0 < target <= 0.25 m/s, duration >= 2 s, repeats >= 1")
    session.post(f"{ESP_BASE_URL}/PID/start", timeout=1).raise_for_status()
    best_by_motor = {}
    trace_path = Path(__file__).with_name(f"pid_tuning_{datetime.now():%Y%m%d_%H%M%S}.csv")
    print(f"Saving trial traces to {trace_path}")
    try:
        with trace_path.open("w", newline="", encoding="utf-8") as trace_file:
            writer = csv.writer(trace_file)
            writer.writerow(("motor", "kp", "ki", "kd", "repeat", "time_s",
                             "target_mps", "measured_mps", "error_mps"))
            for motor_id in motors:
                best = tune_motor(motor_id, target, duration, repeats, writer)
                if best is not None:
                    best_by_motor[motor_id] = best
        # Apply the winning gains at zero target speed. They last until reboot.
        for motor_id, gains in best_by_motor.items():
            tune_command(motor_id, gains, 0.0)
            time.sleep(0.1)
            stop_tuning()
        return best_by_motor
    finally:
        try:
            stop_tuning()
        finally:
            session.post(f"{ESP_BASE_URL}/PID/stop", timeout=1).raise_for_status()


def tune_motor(motor_id, target, duration, repeats, writer):
    name = "left" if motor_id == 0 else "right"
    candidates = [(kp, ki, 0.0) for kp, ki in
                  product((0.5, 1.0, 2.0), (0.0, 2.0, 5.0))]
    best = None
    for stage in range(2):
        for gains in candidates:
            metrics = []
            for repeat in range(repeats):
                samples = run_step_trial(motor_id, gains, target, duration)
                selected = [(tick, error / 1000.0) for tick, side, error, _, _ in samples
                            if side == motor_id]
                if selected:
                    first_tick = selected[0][0]
                    for tick, error in selected:
                        writer.writerow((name, *gains, repeat + 1,
                                         ((tick - first_tick) & 0xFFFFFFFF) / TICKS_PER_SECOND,
                                         target, target - error, error))
                metric, reason = evaluate_step_trial(samples, motor_id, target, duration)
                if metric is None:
                    print(f"{name} {gains}, run {repeat + 1}: {reason}")
                    break
                metrics.append(metric)
            if len(metrics) != repeats:
                continue
            score = (max(m[0] for m in metrics),
                     max(m[1] for m in metrics),
                     mean(m[2] for m in metrics))
            print(f"{name} {gains}: settling={score[0]:.2f}s, "
                  f"overshoot={score[1]:.3f}m/s, tail error={score[2]:.3f}m/s")
            if best is None or score < best[0]:
                best = score, gains
        if stage == 0:
            candidates = ([(best[1][0], best[1][1], kd)
                           for kd in (0.02, 0.05)] if best else [])
    if best is not None:
        print(f"Best tested {name} gains: Kp={best[1][0]}, "
              f"Ki={best[1][1]}, Kd={best[1][2]}")
        return best[1]
    print(f"No settling gains found for {name}; inspect the saved speed trace")
    return None


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tune", action="store_true", help="Run step trials instead of plotting")
    parser.add_argument("--motor", choices=("left", "right", "both"), default="both")
    parser.add_argument("--target", type=float, default=0.2, help="Trial speed in m/s")
    parser.add_argument("--duration", type=float, default=3.0, help="Seconds per trial")
    parser.add_argument("--repeats", type=int, default=2, help="Trials per gain set")
    parser.add_argument("--base-url", default=ESP_BASE_URL, help="Robot HTTP address")
    args = parser.parse_args()
    ESP_BASE_URL = args.base_url.rstrip("/")
    try:
        session.get(f"{ESP_BASE_URL}/status", timeout=3).raise_for_status()
    except requests.RequestException as exc:
        parser.exit(2, f"Cannot reach {ESP_BASE_URL}. Connect to the robot AP and check "
                       f"its IP address, or pass --base-url. ({exc})\n")
    if args.tune:
        selected_motors = (0, 1) if args.motor == "both" else (0,) if args.motor == "left" else (1,)
        try:
            autotune(selected_motors, args.target, args.duration, args.repeats)
        finally:
            session.close()
        sys.exit(0)
    try:
        response = session.post(f"{ESP_BASE_URL}/PID/start", timeout=1)
        response.raise_for_status()
        worker = Thread(target=fetch_pid, daemon=True)
        worker.start()
        graph.show(poll_pid, interval_ms=UPDATE_MS)
    finally:
        stop_polling.set()
        if "worker" in locals():
            worker.join(timeout=1.5)
        try:
            session.post(f"{ESP_BASE_URL}/PID/stop", timeout=1).raise_for_status()
        finally:
            session.close()

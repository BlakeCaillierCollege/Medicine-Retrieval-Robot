"""Plot PID telemetry streamed by the robot's /telemetry/get endpoint."""

import argparse
import struct
import sys
from queue import Empty, Queue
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


def fetch_pid_samples_loop():
    while not stop_polling.is_set():
        try:
            response = session.get(f"{ESP_BASE_URL}/telemetry/get", timeout=1)
            response.raise_for_status()
            payloads.put(response.content)
        except requests.RequestException as exc:
            print(f"PID telemetry: {exc}", file=sys.stderr)
        stop_polling.wait(POLL_SECONDS)


def update_pid_plot():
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


def start_pid_telemetry():
    session.post(f"{ESP_BASE_URL}/telemetry/select", data="pid", timeout=1).raise_for_status()
    session.post(f"{ESP_BASE_URL}/telemetry/start", timeout=1).raise_for_status()


def stop_pid_telemetry():
    session.post(f"{ESP_BASE_URL}/telemetry/stop", timeout=1).raise_for_status()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-url", default=ESP_BASE_URL, help="Robot HTTP address")
    args = parser.parse_args()
    ESP_BASE_URL = args.base_url.rstrip("/")
    try:
        start_pid_telemetry()
        worker = Thread(target=fetch_pid_samples_loop, daemon=True)
        worker.start()
        graph.show(update_pid_plot, interval_ms=UPDATE_MS)
    finally:
        stop_polling.set()
        if "worker" in locals():
            worker.join(timeout=1.5)
        try:
            stop_pid_telemetry()
        finally:
            session.close()

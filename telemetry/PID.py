"""Plot PID telemetry streamed by the robot's /PID/get endpoint."""

import struct
import sys
from queue import Empty, Queue
from threading import Event, Thread

import requests

from graph import Graph


ESP_BASE_URL = "http://192.168.1.177"
SAMPLE_FORMAT = "<Ihhhhhh"
SAMPLE_SIZE = struct.calcsize(SAMPLE_FORMAT)
TICKS_PER_SECOND = 100  # CONFIG_FREERTOS_HZ in sdkconfig.esp32dev
UPDATE_MS = 100
WINDOW_SECONDS = 30
POLL_SECONDS = 0.1

session = requests.Session()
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
            for tick, left_error, left_derivative, left_integral, right_error, right_derivative, right_integral in struct.iter_unpack(
                SAMPLE_FORMAT, payload
            ):
                if last_tick is not None:
                    elapsed_ticks += (tick - last_tick) & 0xFFFFFFFF
                last_tick = tick
                graph.add_sample(
                    elapsed_ticks / TICKS_PER_SECOND,
                    {
                        "Left motor error": left_error / 1000.0,
                        "Left motor integral": left_integral / 1000.0,
                        "Right motor error": right_error / 1000.0,
                        "Right motor integral": right_integral / 1000.0,
                    },
                )
    except ValueError as exc:
        print(f"PID telemetry: {exc}", file=sys.stderr)


if __name__ == "__main__":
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

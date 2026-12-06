"""Shared live plotting code for the robot's HTTP telemetry endpoint."""

import argparse
import math
import struct
import sys
import time
from queue import Empty, Queue
from threading import Event, Thread

import requests

from graph import Graph


STREAM_NAMES = {"gyro": "gyroscope", "accelerometer": "accelerometer"}
SAMPLE_FORMAT = "<fff"
SAMPLE_SIZE = struct.calcsize(SAMPLE_FORMAT)
UNITS = {"gyro": "degrees/s", "accelerometer": "g"}
COLORS = ("#f87171", "#4ade80", "#60a5fa")
def run(kind):
    parser = argparse.ArgumentParser(description=f"Plot live {kind} X, Y, and Z data")
    parser.add_argument("--base-url", default="http://192.168.4.1",
                        help="Robot HTTP address (default: http://192.168.4.1)")
    parser.add_argument("--window", type=float, default=30.0,
                        help="Visible time span in seconds (default: 30)")
    args = parser.parse_args()
    if args.window <= 0:
        parser.error("--window must be positive")

    graph = Graph(f"Live {kind.title()} Data", window_seconds=args.window,
                  ylabel=UNITS[kind])
    for axis, color in zip("XYZ", COLORS):
        graph.add_line(axis, color=color)
    status_text = graph.ax.text(0.02, 0.98, "Waiting for IMU data...",
                                transform=graph.ax.transAxes, va="top", color="#fbbf24")

    samples = Queue()
    status_updates = Queue()
    stop = Event()
    base_url = args.base_url.rstrip("/")

    def fetch():
        session = requests.Session()
        session.trust_env = False  # The robot AP does not provide Internet access.
        last_error = None
        connected = False
        active = False
        try:
            while not stop.is_set():
                try:
                    if not active:
                        session.post(f"{base_url}/telemetry/select",
                                     data=STREAM_NAMES[kind], timeout=1.0).raise_for_status()
                        session.post(f"{base_url}/telemetry/start", timeout=1.0).raise_for_status()
                        active = True
                    response = session.get(f"{base_url}/telemetry/get", timeout=1.0)
                    response.raise_for_status()
                    if len(response.content) % SAMPLE_SIZE:
                        raise ValueError("incomplete IMU sample")
                    readings = list(struct.iter_unpack(SAMPLE_FORMAT, response.content))
                    received_at = time.monotonic()
                    for index, values in enumerate(readings):
                        if not all(math.isfinite(value) for value in values):
                            raise ValueError("non-finite IMU reading")
                        sample_time = received_at - 0.05 * (len(readings) - index - 1)
                        samples.put((sample_time, values))
                    if not connected:
                        status_updates.put(("Connected to /telemetry/get", "#4ade80"))
                        connected = True
                    last_error = None
                except (requests.RequestException, ValueError) as exc:
                    connected = False
                    active = False
                    message = str(exc)
                    if message != last_error:
                        print(f"IMU telemetry: {message}", file=sys.stderr)
                        status_updates.put((f"IMU error: {message[:100]}", "#f87171"))
                        last_error = message
                stop.wait(0.05)  # The MPU task updates every 50 ms.
        finally:
            if active:
                try:
                    session.post(f"{base_url}/telemetry/stop", timeout=1.0).raise_for_status()
                except requests.RequestException:
                    pass
            session.close()

    first_sample_time = None
    sample_count = 0

    def poll():
        nonlocal first_sample_time, sample_count
        while True:
            try:
                timestamp, values = samples.get_nowait()
            except Empty:
                break
            if first_sample_time is None:
                first_sample_time = timestamp

            graph.add_sample(timestamp - first_sample_time, dict(zip("XYZ", values)))
            sample_count += 1
        while True:
            try:
                label, color = status_updates.get_nowait()
            except Empty:
                break
            status_text.set_text(f"{label} ({sample_count} samples)")
            status_text.set_color(color)

    worker = Thread(target=fetch, daemon=True)
    worker.start()
    try:
        graph.show(poll, interval_ms=50)
    finally:
        stop.set()
        worker.join(timeout=1.5)

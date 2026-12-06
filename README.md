# Medicine Retrieval Robot

The ESP32 runs as a Wi-Fi access point and hosts the control page. Set `AP_SSID`
and `AP_PASSWORD` in `include/secrets.hpp` (see `include/secrets.example.hpp`). The
password must be 8 to 63 characters. `include/secrets.hpp` is local and ignored
by Git.

Build and upload the firmware with `pio run -e esp32dev -t upload`. Connect your
computer or phone to the AP named by `AP_SSID`, then open
`http://192.168.4.1` in a browser. The serial monitor (`pio device monitor`)
prints the AP's actual address at startup. The telemetry plotting script in
`telemetry/PID.py` uses the same address.

This AP gives direct access to the robot but does not provide Internet access.

## IMU plots

After uploading the firmware, connect your computer to the robot AP and run
`python telemetry/gyroscope.py` or `python telemetry/accelerometer.py`.
The plots show raw X, Y, and Z axes live in degrees per second or g.
The IMU and PID plotting scripts read binary samples from `/telemetry/get` over
HTTP. The control page receives pose updates over WebSocket. Only one HTTP
telemetry stream can be selected at a time.
Both scripts show connection errors in the graph and terminal. Use `--base-url`
if the robot uses a different address, `--window` to change the visible time
span.
Install `requests` and `matplotlib` in the Python environment used to run the
scripts.

## PID plot

Run `python telemetry/PID.py` while connected to the robot AP to graph the
left and right motor PID error and integral values. Use `--base-url` if the
robot uses a different address.

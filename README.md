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

## PID tuning

With the robot connected to the computer over its AP and the wheels clear of the
ground, run `python telemetry/PID.py --tune --motor left` to test the left motor.
Use `--motor right` for the right motor, or `--motor both` for both in sequence.
The tuner tries bounded gain sets at 0.2 m/s, repeats each trial twice, and
prints the best tested gains. It stops between trials and stops automatically if
the command connection is lost for 600 ms. `--target`, `--duration`, and
`--repeats` adjust the trial. The reported gains stay active until reboot;
update the `setGains` calls in `src/espControls/main.cpp` to keep them.
Each run saves a `pid_tuning_*.csv` file beside `PID.py` with the target,
measured speed, and error for every trial. If no gains settle, check the
reported peak speed and tail error. A smaller trial target can be tried with
`--target 0.1`; use `--duration 5` if the response needs longer to settle.

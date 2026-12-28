# Platform serial migration

The v2 Mega sketch and PL3.7 now default to 115200 baud. The periodic watchdog poll uses `W\n` and receives `W0\n` or `W1\n`; `C\n` clears the recorded trip. JSON remains available for compatibility and other commands. The one-second firmware watchdog and motor controls are unchanged.

## Deployment

Stop all motion and isolate motor power. Stop PL3.7 and release the Mega serial port before flashing the updated v2 sketch. Update the Pi checkout and installed Hermes firmware plugin together. Restart PL3.7 only after the new firmware is installed. Verify `I` replies `PLBASE`, `W` replies `W0` or `W1`, and watchdog/obstacle/stop protections work before restoring normal operation. The firmware uploader's Mega verification also uses 115200.

For the previous JSON-capable 9600-baud v2 firmware only, launch PL3.7 with `ARDUINO_BAUD=9600 ARDUINO_WATCHDOG_PROTOCOL=json`. Do not use this compatibility setting with the new firmware. Older PL3.5/PL3.6 and original v1 firmware remain historical 9600-baud versions; the AR4 Teensy, Nano and GNSS settings are unchanged.

Run `python3 -m unittest test_arduino_watchdog -v` and compile the Mega sketch before flashing. Compare motion_events.jsonl watchdog_poll latency and valid_reply fields before/after. No response is not proof that the watchdog is healthy.

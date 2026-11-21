# Troubleshooting

| Symptom | Meaning / next check |
|---|---|
| Missing by-id/by-path | Template unconfigured or device identity/path differs; inspect current hardware |
| Resource temporarily unavailable | Another process owns a serial port or bridge lock; inspect the owner and stop it normally, do not delete an active lock |
| Missing motor IDs | Expected topology does not match responding devices; do not remove wheel checks to claim working base control |
| Calibration mismatch | File does not match registers; do not auto-restore someone else's calibration |
| fault with successful get_status RPC | Transport worked, hardware did not; inspect fault and feedback freshness |
| Camera mode rejected | Use exactly advertised width, height, FPS and FOURCC; metadata interfaces are not capture devices |
| Occasional camera decode error | Failed frames are not published; five consecutive read failures stop capture. Try a supported uncompressed mode if appropriate |
| Local port 9090 occupied | Inspect `lsof -nP -iTCP:9090 -sTCP:LISTEN` on the Mac; an existing SSH tunnel may already own it |
| WebSocket refused | Verify rosbridge is listening and the tunnel targets the correct Jetson |
| Unknown custom service type | Start rosbridge using the workspace script so generated ROS interfaces are sourced |
| Python/ROS import failure | Use system-compatible Python 3.10, a system-site-packages venv and the workspace environment |

Hardware diagnostics and matching profiles are required before motion. No runtime simulation backend is provided; test substitutes are deliberately restricted to the test directory.

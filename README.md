# mock_vehicle_server

Standalone mock servers for GCS testing:

- **Vehicle** — MAVLink UDP telemetry / commands
- **Radio** — Silvus StreamScape HTTP API + TLV UDP RSSI/temperature reports (§§5–6)

They run independently so you can exercise radio UI without the vehicle mock (or vice versa).

## Run vehicle mock

```bash
# Default: all health checks pass (Polaris Connect success)
dart run bin/mock_vehicle_server.dart

# Lock health to a Connect Flow POST outcome
dart run bin/mock_vehicle_server.dart --state=success
dart run bin/mock_vehicle_server.dart --state=partial
dart run bin/mock_vehicle_server.dart --state=failure

# Legacy rotating faults / modes every 30 s
dart run bin/mock_vehicle_server.dart --state=cycle
```

Listens on UDP `7000` and sends telemetry to `10.10.10.60:7500`
(the address the GCS binds). See `lib/config/server_config.dart`.

`COMP_HEARTBEAT` and `COMP_TIMESYNC_RESP` are unsigned MAVLink v1
(17-byte heartbeat: CRC, no signature). A GCS parser created with no signing
key accepts that heartbeat and drops a signed one. `UGV_SYSTEM_INFO` and the
command messages stay signed MAVLink v2, which is what ICD v2.0 specifies for
those messages.

On start it also launches a GStreamer H.264 RTP test pattern to `udp://127.0.0.1:5000`
(`gst-launch-1.0` must be on `PATH`).

### Health scenarios (Polaris Connect Flow)

GCS maps `UGV_SYSTEM_INFO` into Battery / Motor / Sensor POST rows. Use `--state=` to hold one outcome:

| `--state` | Battery | Motor | Sensor | GCS header |
|-----------|---------|-------|--------|------------|
| `success` (default) | pass | pass | pass | Connection Successful! Please wait redirecting …… |
| `partial` | pass | **fail** | pass | Error Detected, Please Contact Technical Support for resolution |
| `failure` | **fail** | **fail** | **fail** | Error Detected, Please Contact Technical Support for resolution |
| `cycle` | rotates | rotates | rotates | changes every ~5–10 s |

**GCS must use the mock network profile** or commands never reach this process:

```dart
// scout-td0-GCS/lib/core/constants/app_constants.dart
static const AppNetworkProfile profile = AppNetworkProfile.mock;
```

| Direction | Address |
|-----------|---------|
| GCS → mock (control) | UDP broadcast, mock listens on `0.0.0.0:7000` |
| Mock → GCS (heartbeat and status) | `10.10.10.60:7500` |

The GCS binds `10.10.10.60:7500`. A packet sent to `255.255.255.255:7500` is not delivered to that socket, so telemetry is addressed to `10.10.10.60`.

If the bind fails and the link stays disconnected, this machine does not have that address yet:

```bash
sudo ip addr add 10.10.10.60/32 dev lo
```

### ICD v2.0 MAVLink compliance (Ethernet ICD §3.6 & Serial ICD §3.2.4)

Dialect: `scout_mavlink_dart` **`improvements/v2_icd`** (same package as GCS).

| ICD | Message | ID / cmd | Rate / notes |
|-----|---------|----------|--------------|
| 3.6.1.1 | COMP_HEARTBEAT (`HEARTBEAT`) | 0 | 1 Hz outbound, MAVLink v1, no signature |
| 3.6.1.2 | COMP_TIMESYNC_RESP (`TIMESYNC`) | 111 | reply when `tc1==0`, MAVLink v1, no signature |
| 3.6.1.3 | COMP_UGV_STATUS (`UGV_SYSTEM_INFO`) | 50001 | 1 Hz, 33-byte payload (health, SoC, vehicle status, IMU roll/pitch, GNSS heading/lat/lon, distances, camera, home, tilt limits, alerts) |
| 3.6.2.1 | GCS_SW_CONFIG_INFO | 18000 | one-time inbound (logged) |
| 3.6.2.2 | GCS_HEARTBEAT (`HEARTBEAT`) | 0 | 1 Hz inbound |
| 3.6.2.3 | GCS_TIMESYNC_REQ (`TIMESYNC`) | 111 | 0.1 Hz inbound |
| 3.6.2.4 | GCS_ARM_COMMAND | cmd **400** | handled (`vehicle_status` enable state) |
| 3.6.2.5 | GCS_ACT_LIM_COMMAND | cmd **176** | handled (`param2` actuation limit 1–3; `param3` fallback for HC) |
| 3.6.2.6 | GCS_LIGHT_CONTROL_COMMAND | cmd **31901** | handled |
| 3.6.2.7 | GCS_MANUAL_CONTROL_COMMAND (`MANUAL_CONTROL`) | 69 | 50 Hz inbound (1 Hz gated log) |
| 3.6.2.8 | GCS_CAM_VIEW_COMMAND | cmd **31902** | handled (`selected_cam` layout/view/type) |
| 3.6.2.9 | GCS_REMOTE_EMERGENCY_COMMAND | cmd **31904** | handled (`vehicle_status` mobility state) |
| 3.6.2.10 | GCS_SET_TILT_LIM_COMMAND | cmd **31905** | handled (`tilt_limits` side tilt & max climb) |
| 3.6.2.11 | GCS_SET_HOME_LOCATION_COMMAND | cmd **179** | latch GNSS → `home_lat`/`home_lon` |

## Run radio mock (independent)

```bash
# Default: exact §5 Table 2 RSSI TLV (109 bytes) + §6 temperature framing
dart run bin/mock_radio_server.dart

# Dynamic threshold bands instead of Table 2
dart run bin/mock_radio_server.dart --dynamic --state=warning

# No-traffic keepalive (all RSSI fields 999)
dart run bin/mock_radio_server.dart --keepalive

dart run bin/mock_radio_server.dart --auto-cycle=30
```

| Endpoint | Purpose |
|----------|---------|
| `http://<gcsRadioIp>:80/streamscape_api` | Silvus JSON-RPC (RSSI/temp reporting config) |
| `GET/POST http://0.0.0.0:80/control/radio-state` | Force state / keepalive / manual-sample flags |

Enable RSSI streaming (required before UDP RSSI reports):

```bash
curl -X POST -d '{"jsonrpc":"2.0","method":"rssi_report_enable","params":["1"],"id":1}' \
  http://192.168.168.153/streamscape_api
```

TLV reports default to `gcsHostSystemIp:udpStreamingPort` from `ServerConfig`.

## Layout

```
bin/mock_vehicle_server.dart   # MAVLink vehicle only
bin/mock_radio_server.dart     # Silvus radio only (§§5–6)
lib/radio/                     # Radio simulation stack
  radio_mock_server.dart       # Facade used by the radio entrypoint
  radio_simulator.dart
  radio_http_server.dart
  radio_udp_streamer.dart
  radio_tlv_encoder.dart       # Null-terminated TLV per §4
  radio_thresholds.dart
lib/config/server_config.dart
test/radio_tlv_encoder_test.dart
```

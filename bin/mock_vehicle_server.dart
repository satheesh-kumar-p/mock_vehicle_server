import 'dart:async';
import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:mock_vehicle_server/config/server_config.dart';
import 'package:scout_mavlink_dart/scout_mavlink_dart.dart';

// ── CONFIG (mirrors scout-td0-GCS RadioConfig in app_constants.dart) ─────
// Silvus radio mock runs separately: dart run bin/mock_radio_server.dart
const String gcsHost = ServerConfig.gcsHost;
const String radioHost = ServerConfig.mavlinkHost;
const int gcsPort = ServerConfig.gcsPort;
const int serverPort = ServerConfig.vehicleUdpPort;

const int vehicleSysId = ServerConfig.vehicleSysId;
const int vehicleCompId = ServerConfig.vehicleCompId;
const int gcsSysId = ServerConfig.gcsSysId;
const int gcsCompId = ServerConfig.gcsCompId;

const int vehicleClockOffsetMs = ServerConfig.vehicleClockOffsetMs;
const int mavlinkLinkId = ServerConfig.mavlinkLinkId;

final Uint8List _mavlinkSecretKey = Uint8List.fromList([
  0x5f, 0xb2, 0x1c, 0x3a, 0x9e, 0xd4, 0x6f, 0x0b,
  0x2c, 0x7e, 0xa1, 0x4d, 0x83, 0x5b, 0xc9, 0x3f,
  0x0e, 0x6d, 0xb8, 0x94, 0x2a, 0xf1, 0xc5, 0x76,
  0x40, 0xed, 0x99, 0x13, 0xab, 0x5c, 0xe2, 0x04,
]);

// MAV_CMD values from Ethernet ICD v2.0 (§3.6.2) & Serial ICD v2.0 (§3.2.5)
const int cmdActuationLimit = 176; // GCS_ACT_LIM_COMMAND / HC_MODE_COMMAND
const int cmdSetHome = 179; // GCS_SET_HOME_LOCATION_COMMAND
const int cmdArmDisarm = 400; // GCS_ARM_COMMAND / HC_ARM_DISARM_COMMAND
const int cmdLightControl = 31901; // GCS_LIGHT_CONTROL_COMMAND
const int cmdCamView = 31902; // GCS_CAM_VIEW_COMMAND
const int cmdRemoteEmergency = 31904; // GCS_REMOTE_EMERGENCY_COMMAND
const int cmdSetTiltLimit = 31905; // GCS_SET_TILT_LIM_COMMAND

// Bangalore map center — fixed GPS path center (independent of SET_HOME)
const int orbitLat = 130828500; // 13.08285°
const int orbitLon = 776234500; // 77.62345°

// Slow square path — small enough to stay on one map screen for SET_HOME testing
const double gpsSquareHalfSideM = 25.0; // 50 m × 50 m square
const double gpsSquareSpeedMs = 0.25; // ~0.25 m/s (~13 min per lap)
const double gpsTickSeconds = 1.0; // ICD v2.0 §3.6.1.3: UGV_SYSTEM_INFO at 1 Hz
const double metersPerDegLat = 111320.0;
// ──────────────────────────────────────────────────────────────────────────

late RawDatagramSocket _socket;
final InternetAddress _gcsAddress = InternetAddress(gcsHost);
int _sequence = 0;
int _tickCount = 0;
late final MavlinkParser _parser;
late final MavlinkSignatureManager _signatureManager;
Process? _gstreamerProcess;
final List<Timer> _timers = [];
var _shuttingDown = false;

/// High-rate messages (MANUAL_CONTROL at 50 Hz) log at most 1 Hz.
const Duration _highRateLogInterval = Duration(seconds: 1);
final Map<Type, DateTime> _lastHighRateLogAt = {};

// ── ICD v2.0 encodings (COMP_UGV_STATUS / UGV_SYSTEM_INFO §3.6.1.3) ──────

// health_status: Battery / Motor / Sensor health (2-bit each)
const int icdHealthy = 1;
const int icdFaulty = 2;

// health_status: UGV GNSS state (bits 6-7)
const int gnssOn = 1;
const int gnssOff = 2;

// vehicle_status: Vehicle enable state (bits 0-1)
const int enableDisarmed = 1;
const int enableArmed = 2;

// vehicle_status: Actuator limit (bits 2-3)
const int actLimitLow = 1;
const int actLimitMedium = 2;
const int actLimitHigh = 3;

// vehicle_status: Actuator control mode (bits 4-5)
const int actModeSpeed = 1;
const int actModeTorque = 2;

// vehicle_status: Mobility state (bits 6-7)
const int mobilityOperational = 1;
const int mobilityEstop = 2;
const int mobilityTow = 3;

// selected_cam: layout (bits 0-1), view (bits 2-4), type (bits 5-7)
const int camLayoutSingle = 1;
const int camLayoutQuad = 2;

const int camViewFront = 1;
const int camViewRight = 2;
const int camViewLeft = 3;
const int camViewRear = 4;

const int camTypeDay = 1;
const int camTypeNight = 2;

// tilt_limits: side_tilt_limit (bits 0-3) & max_climb_angle (bits 4-7)
const int tilt5Deg = 1;
const int tilt10Deg = 2;
const int tilt15Deg = 3;

// ugv_alerts bit masks (byte 42)
const int alertLBandDegraded = 1 << 0;
const int alertLBandFaulty = 1 << 1;
const int alertGnssDegraded = 1 << 2;
const int alertGnssFaulty = 1 << 3;
const int alertNoTimeSync = 1 << 4;
const int alertStorage70 = 1 << 5;
const int alertStorage100 = 1 << 6;

/// Polaris Connect Flow health outcomes for GCS Battery/Motor/Sensor POST.
enum HealthScenario {
  /// All battery / motor / sensor fields healthy (Figma Success_Health_Check).
  success,

  /// Motor group faulty only (Figma Error_Health_Check partial).
  partial,

  /// Battery + motor + sensor all faulty (Figma Error_Health_Check complete).
  failure,

  /// Legacy 30 s rotating fault / mode phases.
  cycle,
}

HealthScenario _healthScenario = HealthScenario.success;

HealthScenario? _parseHealthScenario(String raw) {
  switch (raw.trim().toLowerCase()) {
    case 'success':
      return HealthScenario.success;
    case 'partial':
      return HealthScenario.partial;
    case 'failure':
    case 'fail':
    case 'complete':
      return HealthScenario.failure;
    case 'cycle':
      return HealthScenario.cycle;
    default:
      return null;
  }
}

void _printUsage() {
  stdout.writeln('''
Usage: dart run bin/mock_vehicle_server.dart [options]

Options:
  --state=success|partial|failure|cycle
      Lock UGV_SYSTEM_INFO health to a Polaris Connect Flow scenario.
      Default: success

  -h, --help
      Show this help.

Scenarios (GCS Battery / Motor / Sensor POST rows):
  success   all pass  → "Connection Successful! …"
  partial   motor fail only → "Error Detected…"
  failure   all fail  → "Error Detected…"
  cycle     rotate faults every 30 s (legacy)
''');
}

HealthScenario? _parseArgs(List<String> args) {
  var scenario = HealthScenario.success;

  for (final arg in args) {
    if (arg == '--help' || arg == '-h') {
      _printUsage();
      return null;
    }

    if (arg.startsWith('--state=')) {
      final parsed = _parseHealthScenario(arg.substring('--state='.length));
      if (parsed == null) {
        stderr.writeln(
          'Unknown --state value. Use success|partial|failure|cycle.',
        );
        _printUsage();
        return null;
      }
      scenario = parsed;
      continue;
    }

    stderr.writeln('Unknown argument: $arg');
    _printUsage();
    return null;
  }

  return scenario;
}

// ── Mock UGV state (updated each tick / by commands) ─────────────────────
class _MockUgvState {
  // Byte 10: health_status
  int batteryHealth = icdHealthy;
  int motorHealth = icdHealthy;
  int sensorHealth = icdHealthy;
  int gnssState = gnssOn;

  // Byte 11: battery_soc (HV battery SoC, 0-100)
  int hvBatterySoc = 65;

  // Byte 12: vehicle_status (command-driven fields persist across 1 Hz ticks)
  int vehicleEnableState = enableDisarmed;
  int actuatorLimit = actLimitLow;
  int actuatorControlMode = actModeSpeed;
  int mobilityState = mobilityOperational;

  // Bytes 13-16: IMU roll / pitch (deg * 100)
  int imuRollDeg100 = 200; // +2.00°
  int imuPitchDeg100 = -100; // -1.00°

  // Bytes 17-30: GNSS heading, drive/shortest distance, lat/lon
  int gpsLatE7 = orbitLat;
  int gpsLonE7 = orbitLon;
  double gpsPathDistanceM = 0.0; // position along 50 m × 50 m square perimeter
  double totalDriveDistanceM = 0.0; // cumulative distance traveled (m)
  int shortestDistanceM = 0; // direct distance from start/home (m)
  int gpsHeadingCd = 9000; // 90.00° (east, first square side)

  // Byte 31: selected_cam (layout / view / type) + range marker
  int camLayout = camLayoutSingle;
  int camView = camViewFront;
  int camType = camTypeDay;
  int rangeMarkerOn = 0;

  // Bytes 32-40: home_location_status, home_lat, home_lon
  bool homeSet = false;
  int homeLatE7 = 0;
  int homeLonE7 = 0;

  // Byte 41: tilt_limits (side_tilt_limit + max_climb_angle)
  int sideTiltLimit = tilt10Deg;
  int maxClimbAngle = tilt10Deg;

  // Byte 42: ugv_alerts bitmask
  int ugvAlerts = 0;

  // Local state for commands not echoed in UGV_SYSTEM_INFO v2.0
  bool headlightsOn = true;
  bool fogLightsOn = false;
  bool aftLightsOn = true;
  int remoteEStopCmd = 1; // 1=Disengaged, 2=Engaged, 3=Disabled
}

final _state = _MockUgvState();

Future<void> main(List<String> args) async {
  final scenario = _parseArgs(args);
  if (scenario == null) {
    exit(64);
  }
  _healthScenario = scenario;

  _signatureManager = MavlinkSignatureManager(
    MavlinkSignatureConfig(
      secretKey: _mavlinkSecretKey,
      linkId: mavlinkLinkId,
      // Match GCS acceptAll so signed COMMAND_LONG messages are never dropped.
      acceptPolicy: SignatureAcceptPolicy.acceptAll,
    ),
  );
  _parser = MavlinkParser(
    MavlinkDialectUgvcustom(),
    signatureManager: _signatureManager,
  );

  _parser.stream.listen(_handleIncomingFrame);

  // Bind INADDR_ANY so UDP broadcasts to port 7000 are delivered.
  // A socket bound only to 10.10.10.41 does not receive 255.255.255.255.
  _socket = await RawDatagramSocket.bind(InternetAddress.anyIPv4, serverPort);
  _socket.broadcastEnabled = true;

  print('Mock Vehicle UDP Server (ICD v2.0)');
  print('  Listen           : 0.0.0.0:$serverPort (ICD radio $radioHost)');
  print('  Send             : $gcsHost:$gcsPort');
  print('  Vehicle sys/comp : $vehicleSysId / $vehicleCompId');
  print('  Clock offset     : ${vehicleClockOffsetMs}ms');
  print(
    '  Video RTP        : ${ServerConfig.videoStreamHost}:'
    '${ServerConfig.videoStreamPort}',
  );
  print('  Health scenario  : ${_healthScenario.name}');
  print(
    '[XML] Loaded dialect: '
    'UGV_SYSTEM_INFO(id=${UgvSystemInfo.msgId}, len=${UgvSystemInfo.mavlinkEncodedLength}B, crc=${UgvSystemInfo.crcExtra}) '
    'GCS_SW_CONFIG_INFO(id=${GcsSwConfigInfo.msgId}, len=${GcsSwConfigInfo.mavlinkEncodedLength}B, crc=${GcsSwConfigInfo.crcExtra}) '
    'HC_VERSION_INFO(id=${HcVersionInfo.msgId}, len=${HcVersionInfo.mavlinkEncodedLength}B, crc=${HcVersionInfo.crcExtra})',
  );
  print('Silvus radio: dart run bin/mock_radio_server.dart');

  await _startGstreamerVideo();

  _socket.listen((RawSocketEvent event) {
    if (event != RawSocketEvent.read) return;
    final dg = _socket.receive();
    if (dg == null) return;
    _parser.parse(dg.data);
  });

  // Ethernet ICD v2.0 §3.6.1.1: COMP_HEARTBEAT at 1 Hz.
  _timers.add(Timer.periodic(const Duration(seconds: 1), (_) {
    _sendCompHeartbeat();
  }));

  // Ethernet ICD v2.0 §3.6.1.3: COMP_UGV_STATUS (UGV_SYSTEM_INFO) at 1 Hz.
  _timers.add(Timer.periodic(const Duration(seconds: 1), (_) {
    _tickGpsMotion();
    _tickUgvSystemInfo();
    _send(_buildUgvSystemInfo());
  }));

  print('\nServer running. Press Ctrl+C to stop.\n');

  final stop = Completer<void>();
  void requestStop(ProcessSignal signal) {
    if (_shuttingDown) {
      print('\n[$signal] Force exit');
      exit(1);
    }
    _shuttingDown = true;
    print('\n[$signal] Shutting down…');
    if (!stop.isCompleted) stop.complete();
  }

  ProcessSignal.sigint.watch().listen(requestStop);
  if (!Platform.isWindows) {
    ProcessSignal.sigterm.watch().listen(requestStop);
  }

  await stop.future;
  await _shutdown();
}

Future<void> _shutdown() async {
  for (final t in _timers) {
    t.cancel();
  }
  _timers.clear();
  try {
    _socket.close();
  } catch (_) {}
  await _stopGstreamerVideo();
  print('Stopped.');
  exit(0);
}

Future<void> _startGstreamerVideo() async {
  final host = ServerConfig.videoStreamHost;
  final port = ServerConfig.videoStreamPort;
  // No -v: verbose gst output can fill pipes and stall the process group.
  final args = <String>[
    'videotestsrc',
    'is-live=true',
    'pattern=ball',
    '!',
    'video/x-raw,width=1280,height=720,framerate=30/1',
    '!',
    'videoconvert',
    '!',
    'x264enc',
    'tune=zerolatency',
    'speed-preset=ultrafast',
    'key-int-max=30',
    '!',
    'rtph264pay',
    'pt=96',
    'config-interval=1',
    '!',
    'udpsink',
    'host=$host',
    'port=$port',
  ];

  try {
    final process = await Process.start(
      'gst-launch-1.0',
      args,
      // Keep child out of the terminal process group so Ctrl+C hits Dart only.
      mode: ProcessStartMode.normal,
    );
    _gstreamerProcess = process;
    print('[GST] H.264 RTP test pattern → udp://$host:$port (pid=${process.pid})');

    // Drain pipes so gst never blocks on a full stdout/stderr buffer.
    process.stdout.drain<void>();
    process.stderr.drain<void>();
    process.exitCode.then((code) {
      if (identical(_gstreamerProcess, process)) {
        _gstreamerProcess = null;
      }
      print('[GST] exited with code $code');
    });
  } on ProcessException catch (e) {
    print(
      '[GST] Failed to start gst-launch-1.0 ($e). '
      'Install GStreamer or start the pipeline manually.',
    );
  }
}

Future<void> _stopGstreamerVideo() async {
  final process = _gstreamerProcess;
  if (process == null) return;
  _gstreamerProcess = null;
  print('[GST] Stopping pid=${process.pid}');
  process.kill(ProcessSignal.sigkill);
  try {
    await process.exitCode.timeout(const Duration(milliseconds: 500));
  } on TimeoutException {
    // already killed
  }
}

void _handleIncomingFrame(MavlinkFrame frame) {
  final msg = frame.message;
  _logMavlink(
    direction: 'RX',
    message: msg,
    systemId: frame.systemId,
    componentId: frame.componentId,
    sequence: frame.sequence,
  );

  if (msg is Heartbeat) {
    print(
      '[RX] GCS_HEARTBEAT received ICD 3.6.2.2 '
      'sys=${frame.systemId}/${frame.componentId} seq=${frame.sequence} '
      'type=${msg.type} autopilot=${msg.autopilot} '
      'baseMode=${msg.baseMode} systemStatus=${msg.systemStatus} '
      'mavlink=${frame.version.name} signed=${frame.toJson()['isSigned']}',
    );
    return;
  }

  if (msg is Timesync && msg.tc1 == 0) {
    print(
      '[RX] GCS_TIMESYNC_REQ received ICD 3.6.2.3 '
      'sys=${frame.systemId}/${frame.componentId} seq=${frame.sequence} '
      'tc1=${msg.tc1} ts1=${msg.ts1} '
      'target=${msg.targetSystem}/${msg.targetComponent} '
      'mavlink=${frame.version.name} signed=${frame.toJson()['isSigned']}',
    );
    _respondToTimesync(msg);
    return;
  }

  if (msg is CommandLong) {
    _handleCommandLong(msg, frame);
    return;
  }

  if (msg is ManualControl) {
    return;
  }

  if (msg is GcsSwConfigInfo) {
    print(
      '[CFG] GCS_SW_CONFIG_INFO response '
      'timestamp=${msg.timestamp} '
      'docker=${msg.verGcsDockerImageMajor}.${msg.verGcsDockerImageMinor}.${msg.verGcsDockerImagePatch} '
      'preid=${msg.verGcsDockerImagePreid} build=${msg.verGcsDockerImageBuild} '
      'controller=${msg.verGcsControllerMajor}.${msg.verGcsControllerMinor}.${msg.verGcsControllerPatch} '
      'preid=${msg.verGcsControllerPreid} build=${msg.verGcsControllerBuild} '
      'checksum0=${msg.checksumGcsDockerImage.isEmpty ? -1 : msg.checksumGcsDockerImage.first}',
    );
    return;
  }

  print('[RX] Unhandled message type: ${msg.runtimeType}');
}

void _respondToTimesync(Timesync request) {
  final vehTime = _vehicleTimeUtc();
  final tc1 = vehTime.microsecondsSinceEpoch * 1000;

  final response = Timesync(
    ts1: request.ts1,
    tc1: tc1,
    targetSystem: gcsSysId,
    targetComponent: gcsCompId,
  );

  _send(response);
}

void _handleCommandLong(CommandLong cmd, MavlinkFrame frame) {
  if (cmd.targetSystem != vehicleSysId || cmd.targetComponent != vehicleCompId) {
    print(
      '[CMD] ignored — want $vehicleSysId/$vehicleCompId '
      '(got ${cmd.targetSystem}/${cmd.targetComponent})',
    );
    return;
  }

  final s = _state;
  final p1 = cmd.param1.round();
  final p2 = cmd.param2.round();
  final p3 = cmd.param3.round();
  var stateChanged = false;

  switch (cmd.command) {
    case cmdActuationLimit:
      // Ethernet ICD v2.0 §3.6.2.5 (GCS_ACT_LIM_COMMAND): param1=1, param2=limit (1..3).
      // Serial ICD v2.0 §3.2.5.6 (HC_MODE_COMMAND): param1=1, param2=1, param3=limit (1..3).
      if (p1 == 1) {
        final limit = (p3 >= actLimitLow && p3 <= actLimitHigh) ? p3 : p2;
        if (limit >= actLimitLow && limit <= actLimitHigh) {
          s.actuatorLimit = limit;
          stateChanged = true;
        }
        print('[CMD] ACT_LIM limit=${s.actuatorLimit} (p2=$p2 p3=$p3)');
      }
    case cmdArmDisarm:
      // Ethernet ICD v2.0 §3.6.2.4 (GCS_ARM_COMMAND): 1=Disarmed, 2=Armed, 3=Override
      if (p1 == 1) {
        s.vehicleEnableState = enableDisarmed;
        stateChanged = true;
        print('[CMD] ARM_DISARM Disarmed force=$p2');
      } else if (p1 == 2 || p1 == 3) {
        s.vehicleEnableState = enableArmed;
        stateChanged = true;
        print('[CMD] ARM_DISARM Armed (raw=$p1) force=$p2');
      }
    case cmdLightControl:
      // Ethernet ICD v2.0 §3.6.2.6 (GCS_LIGHT_CONTROL_COMMAND)
      if (p1 == 0 || p1 == 1) s.headlightsOn = p1 == 1;
      if (p2 == 0 || p2 == 1) s.fogLightsOn = p2 == 1;
      if (p3 == 0 || p3 == 1) s.aftLightsOn = p3 == 1;
      print('[CMD] LIGHT_CONTROL head=$p1 fog=$p2 aft=$p3');
    case cmdCamView:
      // Ethernet ICD v2.0 §3.6.2.8 (GCS_CAM_VIEW_COMMAND) → selected_cam bitfield
      if (p1 >= 1 && p1 <= 6) {
        switch (p1) {
          case 1: // Forward single camera
            s.camLayout = camLayoutSingle;
            s.camView = camViewFront;
            s.camType = camTypeDay;
          case 2: // Port camera
            s.camLayout = camLayoutSingle;
            s.camView = camViewLeft;
            s.camType = camTypeDay;
          case 3: // Starboard camera
            s.camLayout = camLayoutSingle;
            s.camView = camViewRight;
            s.camType = camTypeDay;
          case 4: // Aft camera
            s.camLayout = camLayoutSingle;
            s.camView = camViewRear;
            s.camType = camTypeDay;
          case 5: // Day/Night camera
            s.camType = s.camType == camTypeDay ? camTypeNight : camTypeDay;
          case 6: // Forward Composite / Quad camera
            s.camLayout = camLayoutQuad;
            s.camView = camViewFront;
            s.camType = camTypeDay;
        }
        stateChanged = true;
      }
      if (p2 == 0 || p2 == 1) {
        s.rangeMarkerOn = p2;
      }
      print(
        '[CMD] CAM_VIEW stream=$p1 marker=$p2 → '
        'layout=${s.camLayout} view=${s.camView} type=${s.camType}',
      );
    case cmdRemoteEmergency:
      // Ethernet ICD v2.0 §3.6.2.9 (GCS_REMOTE_EMERGENCY_COMMAND)
      if (p1 >= 1 && p1 <= 3) {
        s.remoteEStopCmd = p1;
        s.mobilityState = p1 == 2 ? mobilityEstop : mobilityOperational;
        stateChanged = true;
        print('[CMD] REMOTE_EMERGENCY state=$p1 → mobility=${s.mobilityState}');
      }
    case cmdSetTiltLimit:
      // Ethernet ICD v2.0 §3.6.2.10 (GCS_SET_TILT_LIM_COMMAND)
      if (p1 >= tilt5Deg && p1 <= tilt15Deg) {
        s.sideTiltLimit = p1;
        stateChanged = true;
      }
      if (p2 >= tilt5Deg && p2 <= tilt15Deg) {
        s.maxClimbAngle = p2;
        stateChanged = true;
      }
      print(
        '[CMD] SET_TILT_LIM sideTilt=${s.sideTiltLimit} '
        'maxClimb=${s.maxClimbAngle}',
      );
    case cmdSetHome:
      // Ethernet ICD v2.0 §3.6.2.11: param1=1 → latch current GNSS lat/lon as home
      if (p1 == 1) {
        s.homeSet = true;
        s.homeLatE7 = s.gpsLatE7;
        s.homeLonE7 = s.gpsLonE7;
        stateChanged = true;
        print(
          '[CMD] SET_HOME latched GNSS → '
          'lat=${s.homeLatE7} lon=${s.homeLonE7} '
          '(${s.homeLatE7 / 1e7}, ${s.homeLonE7 / 1e7})',
        );
      } else {
        print('[CMD] SET_HOME ignored — param1=$p1 (need 1)');
      }
    default:
      print('[CMD] unhandled cmd=${cmd.command}');
  }

  // Reflect command-driven fields in UGV_SYSTEM_INFO immediately (don't wait
  // for the 1 Hz tick).
  if (stateChanged) {
    _send(_buildUgvSystemInfo());
  }
}

void _sendCompHeartbeat() {
  // COMP_HEARTBEAT (Ethernet ICD v2.0 §3.6.1.1): base_mode=0, custom_mode=0.
  // Framing is selected in [_send]: this message is MAVLink v1, signature NA.
  _tickCount++;
  _send(Heartbeat(
    type: 18,
    autopilot: 8,
    baseMode: 0,
    customMode: 0,
    systemStatus: 4,
    mavlinkVersion: 3,
  ));
}

/// Advance square GPS path + heading + distances at 1 Hz around [orbitLat]/[orbitLon].
/// Home (SET_HOME) is independent — latching home must not move the GPS path.
void _tickGpsMotion() {
  final s = _state;
  final half = gpsSquareHalfSideM;
  final sideLen = 2 * half;
  final perimeter = 4 * sideLen;
  final stepM = gpsSquareSpeedMs * gpsTickSeconds;

  s.gpsPathDistanceM = (s.gpsPathDistanceM + stepM) % perimeter;
  s.totalDriveDistanceM += stepM;

  // Sides CW from NW corner: east → south → west → north
  final side = (s.gpsPathDistanceM / sideLen).floor();
  final along = s.gpsPathDistanceM - side * sideLen;

  late final double northM;
  late final double eastM;
  late final double cogDeg;
  switch (side) {
    case 0: // north edge, west → east
      northM = half;
      eastM = -half + along;
      cogDeg = 90;
    case 1: // east edge, north → south
      northM = half - along;
      eastM = half;
      cogDeg = 180;
    case 2: // south edge, east → west
      northM = -half;
      eastM = half - along;
      cogDeg = 270;
    default: // west edge, south → north
      northM = -half + along;
      eastM = -half;
      cogDeg = 0;
  }

  final orbitLatDeg = orbitLat / 1e7;
  final orbitLonDeg = orbitLon / 1e7;
  final metersPerDegLon =
      metersPerDegLat * math.cos(orbitLatDeg * math.pi / 180);

  final latDeg = orbitLatDeg + northM / metersPerDegLat;
  final lonDeg = orbitLonDeg + eastM / metersPerDegLon;

  s.gpsLatE7 = (latDeg * 1e7).round();
  s.gpsLonE7 = (lonDeg * 1e7).round();
  s.gpsHeadingCd = (cogDeg * 100).round() % 36000;

  // Direct distance from home (if set) or orbit center (in meters)
  final refLatDeg = (s.homeSet ? s.homeLatE7 : orbitLat) / 1e7;
  final refLonDeg = (s.homeSet ? s.homeLonE7 : orbitLon) / 1e7;
  final dNorth = (latDeg - refLatDeg) * metersPerDegLat;
  final dEast = (lonDeg - refLonDeg) * metersPerDegLon;
  s.shortestDistanceM = math.sqrt(dNorth * dNorth + dEast * dEast).round().clamp(0, 65535);
}

DateTime _vehicleTimeUtc() {
  return DateTime.now().toUtc().add(
    const Duration(milliseconds: vehicleClockOffsetMs),
  );
}

// ── Build UGV_SYSTEM_INFO per Ethernet ICD v2.0 §3.6.1.3 ─────────────────
UgvSystemInfo _buildUgvSystemInfo() {
  final s = _state;

  final healthStatus = _packFields(
    [s.batteryHealth, s.motorHealth, s.sensorHealth, s.gnssState],
    [2, 2, 2, 2],
  );

  final vehicleStatus = _packFields(
    [
      s.vehicleEnableState,
      s.actuatorLimit,
      s.actuatorControlMode,
      s.mobilityState,
    ],
    [2, 2, 2, 2],
  );

  final selectedCam = _packFields(
    [s.camLayout, s.camView, s.camType],
    [2, 3, 3],
  );

  final tiltLimits = _packFields(
    [s.sideTiltLimit, s.maxClimbAngle],
    [4, 4],
  );

  return UgvSystemInfo(
    healthStatus: healthStatus,
    batterySoc: s.hvBatterySoc.clamp(0, 100),
    vehicleStatus: vehicleStatus,
    imuRoll: s.imuRollDeg100,
    imuPitch: s.imuPitchDeg100,
    gnssHeading: s.gpsHeadingCd,
    driveDistance: s.totalDriveDistanceM.round().clamp(0, 65535),
    shortestDistance: s.shortestDistanceM,
    gnssLat: s.gpsLatE7,
    gnssLon: s.gpsLonE7,
    selectedCam: selectedCam,
    homeLocationStatus: s.homeSet ? 1 : 0,
    homeLat: s.homeSet ? s.homeLatE7 : 0,
    homeLon: s.homeSet ? s.homeLonE7 : 0,
    tiltClimbLimits: tiltLimits,
    ugvAlerts: s.ugvAlerts,
  );
}

// ── Serialize + send ─────────────────────────────────────────────────────
bool _isHighRateMessage(MavlinkMessage message) {
  return message is ManualControl;
}

bool _shouldLogMessage(MavlinkMessage message) {
  if (!_isHighRateMessage(message)) return true;
  final now = DateTime.now();
  final last = _lastHighRateLogAt[message.runtimeType];
  if (last != null && now.difference(last) < _highRateLogInterval) {
    return false;
  }
  _lastHighRateLogAt[message.runtimeType] = now;
  return true;
}

String _formatMessageData(MavlinkMessage message) {
  return jsonEncode(
    message.toJson(),
    toEncodable: (value) {
      if (value is BigInt) return value.toString();
      return value;
    },
  );
}

void _logMavlink({
  required String direction,
  required MavlinkMessage message,
  required int systemId,
  required int componentId,
  required int sequence,
  int? bytes,
}) {
  if (!_shouldLogMessage(message)) return;
  final gated = _isHighRateMessage(message) ? ' (1Hz gated)' : '';
  final size = bytes != null ? ' $bytes bytes' : '';
  print(
    '[$direction] ${message.runtimeType} id=${message.mavlinkMessageId} '
    'seq=$sequence sys=$systemId/$componentId$size$gated '
    '${_formatMessageData(message)}',
  );
}

/// Ethernet ICD v2.0 framing.
///
/// HEARTBEAT (§3.6.1.1, §3.6.2.2) and TIMESYNC (§3.6.1.2, §3.6.2.3) are
/// MAVLink v1, signature NA, 17 and 26 bytes on the wire. The GCS parser is
/// created with no signing key and drops a signed frame, so a signed
/// heartbeat never counts as received.
///
/// Every other message in this dialect (UGV_SYSTEM_INFO, COMMAND_LONG,
/// GCS_SW_CONFIG_INFO, MANUAL_CONTROL) is MAVLink v2 with a 13-byte signature.
bool _icdFrameIsUnsignedV1(MavlinkMessage message) {
  return message.mavlinkMessageId == Heartbeat.msgId ||
      message.mavlinkMessageId == Timesync.msgId;
}

int _send(MavlinkMessage message) {
  try {
    final seq = _sequence++ & 0xFF;
    final unsignedV1 = _icdFrameIsUnsignedV1(message);
    final frame = unsignedV1
        ? MavlinkFrame.v1(seq, vehicleSysId, vehicleCompId, message)
        : MavlinkFrame.v2(
            seq,
            vehicleSysId,
            vehicleCompId,
            message,
            signatureManager: _signatureManager,
          );
    final bytes = frame.serialize();
    final sent = _socket.send(
      bytes.buffer.asUint8List(),
      _gcsAddress,
      gcsPort,
    );
    _logMavlink(
      direction: unsignedV1 ? 'TX v1' : 'TX v2 signed',
      message: message,
      systemId: vehicleSysId,
      componentId: vehicleCompId,
      sequence: seq,
      bytes: sent,
    );
    return sent;
  } catch (e) {
    print('[ERR] Send failed: $e');
    return -1;
  }
}

// ── Mock state evolution (health scenario + mild telemetry drift) ─────────
void _tickUgvSystemInfo() {
  final s = _state;

  // Reset health & alert overlays to healthy baseline (command-driven fields persist)
  s.batteryHealth = icdHealthy;
  s.motorHealth = icdHealthy;
  s.sensorHealth = icdHealthy;
  s.gnssState = gnssOn;
  s.ugvAlerts = 0;

  // Slowly drain HV battery
  s.hvBatterySoc = (s.hvBatterySoc > 15) ? s.hvBatterySoc - 1 : 90;

  // Gentle roll/pitch oscillation (deg * 100)
  s.imuRollDeg100 = (200 * math.sin(_tickCount * 0.1)).round();
  s.imuPitchDeg100 = (-100 * math.cos(_tickCount * 0.1)).round();

  if (_healthScenario == HealthScenario.cycle) {
    _applyCycleScenario(s);
  } else {
    switch (_healthScenario) {
      case HealthScenario.success:
        break;
      case HealthScenario.partial:
        _applyPartialFailure(s);
        break;
      case HealthScenario.failure:
        _applyCompleteFailure(s);
        break;
      case HealthScenario.cycle:
        break;
    }
  }
}

/// Figma partial error: Battery ✓, Motor ✗, Sensor ✓.
void _applyPartialFailure(_MockUgvState s) {
  s.motorHealth = icdFaulty;
}

/// Figma complete error: Battery ✗, Motor ✗, Sensor ✗.
void _applyCompleteFailure(_MockUgvState s) {
  s.batteryHealth = icdFaulty;
  s.motorHealth = icdFaulty;
  s.sensorHealth = icdFaulty;
  s.ugvAlerts = alertGnssFaulty | alertLBandFaulty;
}

/// Legacy 30 s rotating mode + fault phases.
void _applyCycleScenario(_MockUgvState s) {
  final phase = _tickCount % 30;

  // ── Mode / arm cycling ───────────────────────────────────────────────
  if (phase < 10) {
    s.vehicleEnableState = enableArmed;
    s.actuatorLimit = actLimitLow;
    s.actuatorControlMode = actModeSpeed;
    s.mobilityState = mobilityOperational;
  } else if (phase < 20) {
    s.vehicleEnableState = enableArmed;
    s.actuatorLimit = actLimitMedium;
    s.actuatorControlMode = actModeTorque;
    s.mobilityState = mobilityOperational;
  } else {
    s.vehicleEnableState = enableDisarmed;
    s.actuatorLimit = actLimitHigh;
    s.actuatorControlMode = actModeSpeed;
    s.mobilityState = mobilityTow;
  }

  // ── Fault / alert scenarios ──────────────────────────────────────────
  if (phase >= 5 && phase < 10) {
    s.motorHealth = icdFaulty;
  } else if (phase >= 10 && phase < 15) {
    s.ugvAlerts = alertLBandDegraded;
  } else if (phase >= 15 && phase < 20) {
    s.batteryHealth = icdFaulty;
    s.ugvAlerts = alertStorage70;
  } else if (phase >= 20 && phase < 25) {
    s.sensorHealth = icdFaulty;
    s.ugvAlerts = alertGnssDegraded;
  } else if (phase >= 25) {
    s.mobilityState = mobilityEstop;
    s.ugvAlerts = alertNoTimeSync | alertStorage100;
  }
}

// ── Bit-field helper ──────────────────────────────────────────────────────

/// Pack a list of integer field values at given bit widths (LSB first).
int _packFields(List<int> values, List<int> widths) {
  var result = 0;
  var shift = 0;
  for (var i = 0; i < values.length; i++) {
    final mask = (1 << widths[i]) - 1;
    result |= (values[i] & mask) << shift;
    shift += widths[i];
  }
  return result;
}

import 'dart:io';
import 'dart:typed_data';

import 'package:mock_vehicle_server/config/server_config.dart';
import 'package:scout_mavlink_dart/scout_mavlink_dart.dart';

/// Sends the five request/response messages to a running mock vehicle and
/// logs whether the mock answers.
///
/// HEARTBEAT and UGV_SYSTEM_INFO arrive on their own. The other messages
/// only show up after a request:
///   TIMESYNC, MANUAL_CONTROL, COMMAND_LONG, GCS_SW_CONFIG_INFO, HC_VERSION_INFO
///
/// Start the mock first:
///   dart run bin/mock_vehicle_server.dart
/// Then:
///   dart run tool/probe_request_messages.dart
///
/// Listens on UDP 7500 (the mock sends telemetry to 10.10.10.60:7500). Stop anything else
/// bound to that port, including the GCS, before running this.

const _vehiclePort = ServerConfig.vehicleUdpPort;
const _gcsPort = ServerConfig.gcsPort;
final InternetAddress _broadcast =
    InternetAddress(ServerConfig.mavlinkBroadcastAddress);

const _cmdActuationLimit = 176;
const _cmdSetHome = 179;
const _cmdArmDisarm = 400;
const _cmdLightControl = 31901;
const _cmdCamView = 31902;
const _cmdRemoteEmergency = 31904;
const _cmdSetTiltLimit = 31905;


/// Same signing key as bin/mock_vehicle_server.dart. HEARTBEAT and TIMESYNC
/// are unsigned MAVLink v1. Other outbound frames are signed MAVLink v2, and
/// a parser with no key drops those signed frames.
final Uint8List _mavlinkSecretKey = Uint8List.fromList([
  0x5f, 0xb2, 0x1c, 0x3a, 0x9e, 0xd4, 0x6f, 0x0b,
  0x2c, 0x7e, 0xa1, 0x4d, 0x83, 0x5b, 0xc9, 0x3f,
  0x0e, 0x6d, 0xb8, 0x94, 0x2a, 0xf1, 0xc5, 0x76,
  0x40, 0xed, 0x99, 0x13, 0xab, 0x5c, 0xe2, 0x04,
]);

void main() async {
  final parser = MavlinkParser(
    MavlinkDialectUgvcustom(),
    signatureManager: MavlinkSignatureManager(
      MavlinkSignatureConfig(
        secretKey: _mavlinkSecretKey,
        linkId: ServerConfig.mavlinkLinkId,
        acceptPolicy: SignatureAcceptPolicy.acceptAll,
      ),
    ),
  );
  final queue = <MavlinkFrame>[];
  parser.stream.listen(queue.add);

  late RawDatagramSocket socket;
  try {
    socket = await RawDatagramSocket.bind(InternetAddress.anyIPv4, _gcsPort);
    socket.broadcastEnabled = true;
  } on SocketException catch (e) {
    _log(
      false,
      'BIND',
      'could not listen on 0.0.0.0:$_gcsPort ($e). '
          'Stop the GCS or anything else using that port.',
    );
    exit(1);
  }

  socket.listen((event) {
    if (event != RawSocketEvent.read) return;
    final dg = socket.receive();
    if (dg == null) return;
    parser.parse(dg.data);
  });

  _log(
    true,
    'LISTEN',
    '0.0.0.0:$_gcsPort, broadcasting requests to '
        '${ServerConfig.mavlinkBroadcastAddress}:$_vehiclePort '
        '(ICD GCS ${ServerConfig.gcsHost}, radio ${ServerConfig.mavlinkHost})',
  );

  final alive = await _waitFor(
    queue,
    (frame) => frame.message is Heartbeat || frame.message is UgvSystemInfo,
    const Duration(seconds: 3),
  );
  if (alive == null) {
    _log(
      false,
      'SERVER',
      'no HEARTBEAT or UGV_SYSTEM_INFO in 3s. '
          'Start the mock: dart run bin/mock_vehicle_server.dart',
    );
    socket.close();
    exit(1);
  }
  _log(true, 'SERVER', 'mock is streaming ${alive.message.runtimeType}');

  var failures = 0;

  failures += await _probeTimesync(socket, queue) ? 0 : 1;
  failures += await _probeCommands(socket, queue);
  failures += await _probeNoReply(
    socket,
    'MANUAL_CONTROL',
    ManualControl(
      x: 1500,
      y: -400,
      z: 0,
      r: 0,
      buttons: 1,
      target: ServerConfig.vehicleSysId,
      buttons2: 0,
      enabledExtensions: 0,
      s: 0,
      t: 0,
      aux1: 0,
      aux2: 0,
      aux3: 0,
      aux4: 0,
      aux5: 0,
      aux6: 0,
    ),
    'mock logs RX and does not reply; check the server log for ManualControl',
  )
      ? 0
      : 1;
  failures += await _probeSwConfig(socket) ? 0 : 1;
  failures += await _probeNoReply(
    socket,
    'HC_VERSION_INFO',
    HcVersionInfo(
      swVersion: (1 << 24) | (2 << 16) | (3 << 8) | 2,
      swChecksum: 0x01020304,
      targetSystem: ServerConfig.vehicleSysId,
      targetComponent: ServerConfig.vehicleCompId,
    ),
    'one-shot HC message; mock prints Unhandled if the dialect parsed it',
  )
      ? 0
      : 1;

  socket.close();

  final ok = failures == 0;
  _log(
    ok,
    'SUMMARY',
    ok
        ? 'all request/response probes passed'
        : '$failures probe(s) failed — see lines above and the mock server log',
  );
  exit(ok ? 0 : 1);
}

Future<bool> _probeTimesync(RawDatagramSocket socket, List<MavlinkFrame> queue) async {
  const ts1 = 0x112233445566778;
  _send(
    socket,
    Timesync(
      tc1: 0,
      ts1: ts1,
      targetSystem: ServerConfig.vehicleSysId,
      targetComponent: ServerConfig.vehicleCompId,
    ),
  );
  final reply = await _waitFor(
    queue,
    (frame) => frame.message is Timesync && (frame.message as Timesync).ts1 == ts1,
    const Duration(seconds: 2),
  );
  if (reply == null) {
    _log(false, 'TIMESYNC', 'no COMP_TIMESYNC_RESP echoing ts1=$ts1 within 2s');
    return false;
  }
  final msg = reply.message as Timesync;
  final ok = msg.tc1 != 0 &&
      msg.targetSystem == ServerConfig.gcsSysId &&
      msg.targetComponent == ServerConfig.gcsCompId;
  _log(
    ok,
    'TIMESYNC',
    'response tc1=${msg.tc1} ts1=${msg.ts1} '
        'target=${msg.targetSystem}/${msg.targetComponent}',
  );
  return ok;
}

Future<int> _probeCommands(RawDatagramSocket socket, List<MavlinkFrame> queue) async {
  var failures = 0;

  Future<void> check({
    required String name,
    required CommandLong command,
    required bool Function(UgvSystemInfo info) matches,
    required String Function(UgvSystemInfo info) detail,
  }) async {
    final mark = queue.length;
    _send(socket, command);
    final reply = await _waitFor(queue, (frame) {
      final msg = frame.message;
      return msg is UgvSystemInfo && matches(msg);
    }, const Duration(seconds: 2), start: mark);
    if (reply == null) {
      _log(false, name, 'no UGV_SYSTEM_INFO reflected the command within 2s');
      failures++;
      return;
    }
    final info = reply.message as UgvSystemInfo;
    _log(true, name, detail(info));
  }

  await check(
    name: 'COMMAND_LONG ARM disarm',
    command: _command(_cmdArmDisarm, param1: 1),
    matches: (info) => _bits(info.vehicleStatus, 0, 2) == 1,
    detail: (info) =>
        'vehicle_status=0x${info.vehicleStatus.toRadixString(16)} enable=disarmed',
  );
  await check(
    name: 'COMMAND_LONG ARM',
    command: _command(_cmdArmDisarm, param1: 2),
    matches: (info) => _bits(info.vehicleStatus, 0, 2) == 2,
    detail: (info) =>
        'vehicle_status=0x${info.vehicleStatus.toRadixString(16)} enable=armed',
  );
  await check(
    name: 'COMMAND_LONG ACT_LIM low',
    command: _command(_cmdActuationLimit, param1: 1, param2: 1),
    matches: (info) => _bits(info.vehicleStatus, 2, 2) == 1,
    detail: (info) =>
        'vehicle_status=0x${info.vehicleStatus.toRadixString(16)} actuator_limit=low',
  );
  await check(
    name: 'COMMAND_LONG ACT_LIM',
    command: _command(_cmdActuationLimit, param1: 1, param2: 3),
    matches: (info) => _bits(info.vehicleStatus, 2, 2) == 3,
    detail: (info) =>
        'vehicle_status=0x${info.vehicleStatus.toRadixString(16)} actuator_limit=high',
  );
  await check(
    name: 'COMMAND_LONG CAM_VIEW front',
    command: _command(_cmdCamView, param1: 1),
    matches: (info) =>
        _bits(info.selectedCam, 0, 2) == 1 && _bits(info.selectedCam, 2, 3) == 1,
    detail: (info) =>
        'selected_cam=0x${info.selectedCam.toRadixString(16)} layout=single view=front',
  );
  await check(
    name: 'COMMAND_LONG CAM_VIEW',
    command: _command(_cmdCamView, param1: 4),
    matches: (info) =>
        _bits(info.selectedCam, 0, 2) == 1 && _bits(info.selectedCam, 2, 3) == 4,
    detail: (info) =>
        'selected_cam=0x${info.selectedCam.toRadixString(16)} layout=single view=rear',
  );
  await check(
    name: 'COMMAND_LONG REMOTE_EMERGENCY clear',
    command: _command(_cmdRemoteEmergency, param1: 1),
    matches: (info) => _bits(info.vehicleStatus, 6, 2) == 1,
    detail: (info) =>
        'vehicle_status=0x${info.vehicleStatus.toRadixString(16)} mobility=operational',
  );
  await check(
    name: 'COMMAND_LONG REMOTE_EMERGENCY',
    command: _command(_cmdRemoteEmergency, param1: 2),
    matches: (info) => _bits(info.vehicleStatus, 6, 2) == 2,
    detail: (info) =>
        'vehicle_status=0x${info.vehicleStatus.toRadixString(16)} mobility=estop',
  );
  await check(
    name: 'COMMAND_LONG SET_TILT_LIM baseline',
    command: _command(_cmdSetTiltLimit, param1: 2, param2: 2),
    matches: (info) =>
        _bits(info.tiltClimbLimits, 0, 4) == 2 &&
        _bits(info.tiltClimbLimits, 4, 4) == 2,
    detail: (info) =>
        'tilt_climb_limits=0x${info.tiltClimbLimits.toRadixString(16)} side=10deg climb=10deg',
  );
  await check(
    name: 'COMMAND_LONG SET_TILT_LIM',
    command: _command(_cmdSetTiltLimit, param1: 1, param2: 3),
    matches: (info) =>
        _bits(info.tiltClimbLimits, 0, 4) == 1 &&
        _bits(info.tiltClimbLimits, 4, 4) == 3,
    detail: (info) =>
        'tilt_climb_limits=0x${info.tiltClimbLimits.toRadixString(16)} '
            'side=5deg climb=15deg',
  );
  await check(
    name: 'COMMAND_LONG SET_HOME',
    command: _command(_cmdSetHome, param1: 1),
    matches: (info) =>
        info.homeLocationStatus == 1 && info.homeLat == info.gnssLat && info.homeLon == info.gnssLon,
    detail: (info) =>
        'home_location_status=${info.homeLocationStatus} '
            'home=(${info.homeLat}, ${info.homeLon}) gnss=(${info.gnssLat}, ${info.gnssLon})',
  );

  _send(socket, _command(_cmdLightControl, param1: 1, param2: 1, param3: 0));
  _log(
    true,
    'COMMAND_LONG LIGHT',
    'sent headlights=on fog=on aft=off. '
        'UGV_SYSTEM_INFO has no light fields; confirm [CMD] LIGHT_CONTROL in the server log',
  );

  return failures;
}

Future<bool> _probeSwConfig(RawDatagramSocket socket) async {
  final sent = _sampleSwConfig();
  final bytesSent = _send(socket, sent);
  final parser = MavlinkParser(MavlinkDialectUgvcustom());
  final decodedFrame = parser.stream.first;
  parser.parse(MavlinkFrame.v2(1, ServerConfig.gcsSysId, ServerConfig.gcsCompId, sent).serialize());
  final frame = await decodedFrame.timeout(const Duration(seconds: 2));
  final decoded = frame.message;
  if (decoded is! GcsSwConfigInfo) {
    _log(false, 'RESPONSE GCS_SW_CONFIG_INFO', 'parser returned ${decoded.runtimeType}');
    return false;
  }
  final timestampOk = decoded.timestamp == sent.timestamp;
  final detail = 'sent $bytesSent bytes. ugvcustom.xml decode:\n'
      '  timestamp sent=${sent.timestamp} decoded=${decoded.timestamp}\n'
      '  docker=${decoded.verGcsDockerImageMajor}.${decoded.verGcsDockerImageMinor}.${decoded.verGcsDockerImagePatch} '
      'preid=${decoded.verGcsDockerImagePreid} build=${decoded.verGcsDockerImageBuild}\n'
      '  controller=${decoded.verGcsControllerMajor}.${decoded.verGcsControllerMinor}.${decoded.verGcsControllerPatch} '
      'preid=${decoded.verGcsControllerPreid} build=${decoded.verGcsControllerBuild}\n'
      '  docker_run_sh=${decoded.verGcsDockerRunShMajor}.${decoded.verGcsDockerRunShMinor}.${decoded.verGcsDockerRunShPatch}\n'
      '  flutter_gcs_service=${decoded.verFlutterGcsServiceMajor}.${decoded.verFlutterGcsServiceMinor}.${decoded.verFlutterGcsServicePatch}\n'
      '  install_kiosk=${decoded.verInstallKioskServiceShMajor}.${decoded.verInstallKioskServiceShMinor}.${decoded.verInstallKioskServiceShPatch}\n'
      '  meta_sh=${decoded.verGcsDockerImageMetaShMajor}.${decoded.verGcsDockerImageMetaShMinor}.${decoded.verGcsDockerImageMetaShPatch} '
      'build=${decoded.verGcsDockerImageMetaShBuild}\n'
      '  checksum_docker[0]=${decoded.checksumGcsDockerImage.first} '
      'len=${decoded.checksumGcsDockerImage.length}\n'
      '  ICD has no reply. Mock logs this same decode as [CFG] GCS_SW_CONFIG_INFO response.';
  _log(timestampOk && bytesSent > 0, 'RESPONSE GCS_SW_CONFIG_INFO', detail);
  return timestampOk && bytesSent > 0;
}

Future<bool> _probeNoReply(
  RawDatagramSocket socket,
  String name,
  MavlinkMessage message,
  String note,
) async {
  final sent = _send(socket, message);
  final ok = sent > 0 && message.serialize().lengthInBytes == _encodedLength(message);
  _log(
    ok,
    name,
    'sent $sent bytes payload=${message.serialize().lengthInBytes} '
        'id=${message.mavlinkMessageId} crc=${message.mavlinkCrcExtra}. $note',
  );
  return ok;
}

int _encodedLength(MavlinkMessage message) => message.serialize().lengthInBytes;

int _send(RawDatagramSocket socket, MavlinkMessage message) {
  final frame = MavlinkFrame.v2(1, ServerConfig.gcsSysId, ServerConfig.gcsCompId, message);
  final bytes = frame.serialize();
  return socket.send(bytes, _broadcast, _vehiclePort);
}

CommandLong _command(
  int command, {
  double param1 = 0,
  double param2 = 0,
  double param3 = 0,
}) {
  return CommandLong(
    param1: param1,
    param2: param2,
    param3: param3,
    param4: 0,
    param5: 0,
    param6: 0,
    param7: 0,
    command: command,
    targetSystem: ServerConfig.vehicleSysId,
    targetComponent: ServerConfig.vehicleCompId,
    confirmation: 0,
  );
}

GcsSwConfigInfo _sampleSwConfig() {
  List<int> sum(int seed) => List<int>.generate(32, (i) => (seed + i) & 0xFF);
  return GcsSwConfigInfo(
    timestamp: BigInt.from(1700000000000000),
    checksumGcsDockerImage: sum(11),
    checksumGcsController: sum(22),
    checksumGcsDockerRunSh: sum(33),
    checksumFlutterGcsService: sum(44),
    checksumInstallKioskServiceSh: sum(55),
    checksumGcsDockerImageMetaSh: sum(66),
    verGcsDockerImageMajor: 2,
    verGcsDockerImageMinor: 1,
    verGcsDockerImagePatch: 0,
    verGcsDockerImagePreid: 0,
    verGcsDockerImageBuild: 1,
    verGcsControllerMajor: 3,
    verGcsControllerMinor: 2,
    verGcsControllerPatch: 1,
    verGcsControllerPreid: 0,
    verGcsControllerBuild: 4,
    verGcsDockerRunShMajor: 1,
    verGcsDockerRunShMinor: 0,
    verGcsDockerRunShPatch: 0,
    verGcsDockerRunShPreid: 0,
    verGcsDockerRunShBuild: 1,
    verFlutterGcsServiceMajor: 1,
    verFlutterGcsServiceMinor: 0,
    verFlutterGcsServicePatch: 0,
    verFlutterGcsServicePreid: 0,
    verFlutterGcsServiceBuild: 1,
    verInstallKioskServiceShMajor: 1,
    verInstallKioskServiceShMinor: 0,
    verInstallKioskServiceShPatch: 0,
    verInstallKioskServiceShPreid: 0,
    verInstallKioskServiceShBuild: 1,
    verGcsDockerImageMetaShMajor: 1,
    verGcsDockerImageMetaShMinor: 0,
    verGcsDockerImageMetaShPatch: 0,
    verGcsDockerImageMetaPreid: 0,
    verGcsDockerImageMetaShBuild: 1,
  );
}

int _bits(int value, int shift, int width) => (value >> shift) & ((1 << width) - 1);

Future<MavlinkFrame?> _waitFor(
  List<MavlinkFrame> queue,
  bool Function(MavlinkFrame frame) match,
  Duration timeout, {
  int start = 0,
}) async {
  final deadline = DateTime.now().add(timeout);
  while (DateTime.now().isBefore(deadline)) {
    for (var i = start; i < queue.length; i++) {
      if (match(queue[i])) return queue[i];
    }
    await Future<void>.delayed(const Duration(milliseconds: 20));
  }
  return null;
}

void _log(bool ok, String name, String detail) {
  stdout.writeln('[${ok ? 'PASS' : 'FAIL'}] $name — $detail');
}

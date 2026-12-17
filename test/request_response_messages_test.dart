import 'dart:io';
import 'dart:typed_data';

import 'package:flutter_test/flutter_test.dart';
import 'package:scout_mavlink_dart/scout_mavlink_dart.dart';

/// Messages the GCS sends or receives on the Ethernet link.
const _gcsMessageNames = <String>[
  'HEARTBEAT',
  'TIMESYNC',
  'MANUAL_CONTROL',
  'COMMAND_LONG',
  'GCS_SW_CONFIG_INFO',
  'UGV_SYSTEM_INFO',
];


/// ICD v2.0 field layout, independent of the generated Dart classes.
/// A mismatch means ugvcustom.xml does not match this payload contract.
const _expected = <String, _ExpectedMessage>{
  'HEARTBEAT': _ExpectedMessage(
    id: 0,
    payloadLength: 9,
    crcExtra: 50,
    fields: [
      _ExpectedField('uint8_t', 'type'),
      _ExpectedField('uint8_t', 'autopilot'),
      _ExpectedField('uint8_t', 'base_mode'),
      _ExpectedField('uint32_t', 'custom_mode'),
      _ExpectedField('uint8_t', 'system_status'),
      _ExpectedField('uint8_t_mavlink_version', 'mavlink_version'),
    ],
  ),
  'TIMESYNC': _ExpectedMessage(
    id: 111,
    payloadLength: 18,
    crcExtra: 198,
    fields: [
      _ExpectedField('int64_t', 'tc1'),
      _ExpectedField('int64_t', 'ts1'),
      _ExpectedField('uint8_t', 'target_system'),
      _ExpectedField('uint8_t', 'target_component'),
    ],
  ),
  'MANUAL_CONTROL': _ExpectedMessage(
    id: 69,
    payloadLength: 30,
    crcExtra: 243,
    fields: [
      _ExpectedField('uint8_t', 'target'),
      _ExpectedField('int16_t', 'x'),
      _ExpectedField('int16_t', 'y'),
      _ExpectedField('int16_t', 'z'),
      _ExpectedField('int16_t', 'r'),
      _ExpectedField('uint16_t', 'buttons'),
      _ExpectedField('uint16_t', 'buttons2', extension: true),
      _ExpectedField('uint8_t', 'enabled_extensions', extension: true),
      _ExpectedField('int16_t', 's', extension: true),
      _ExpectedField('int16_t', 't', extension: true),
      _ExpectedField('int16_t', 'aux1', extension: true),
      _ExpectedField('int16_t', 'aux2', extension: true),
      _ExpectedField('int16_t', 'aux3', extension: true),
      _ExpectedField('int16_t', 'aux4', extension: true),
      _ExpectedField('int16_t', 'aux5', extension: true),
      _ExpectedField('int16_t', 'aux6', extension: true),
    ],
  ),
  'COMMAND_LONG': _ExpectedMessage(
    id: 76,
    payloadLength: 33,
    crcExtra: 152,
    fields: [
      _ExpectedField('uint8_t', 'target_system'),
      _ExpectedField('uint8_t', 'target_component'),
      _ExpectedField('uint16_t', 'command'),
      _ExpectedField('uint8_t', 'confirmation'),
      _ExpectedField('float', 'param1'),
      _ExpectedField('float', 'param2'),
      _ExpectedField('float', 'param3'),
      _ExpectedField('float', 'param4'),
      _ExpectedField('float', 'param5'),
      _ExpectedField('float', 'param6'),
      _ExpectedField('float', 'param7'),
    ],
  ),
  'GCS_SW_CONFIG_INFO': _ExpectedMessage(
    id: 18000,
    payloadLength: 230,
    crcExtra: 126,
    fields: [
      _ExpectedField('uint64_t', 'timestamp'),
      _ExpectedField('uint8_t[32]', 'checksum_gcs_docker_image'),
      _ExpectedField('uint8_t[32]', 'checksum_gcs_controller'),
      _ExpectedField('uint8_t[32]', 'checksum_gcs_docker_run_sh'),
      _ExpectedField('uint8_t[32]', 'checksum_flutter_gcs_service'),
      _ExpectedField('uint8_t[32]', 'checksum_install_kiosk_service_sh'),
      _ExpectedField('uint8_t[32]', 'checksum_gcs_docker_image_meta_sh'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_image_major'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_image_minor'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_image_patch'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_image_preid'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_image_build'),
      _ExpectedField('uint8_t', 'ver_gcs_controller_major'),
      _ExpectedField('uint8_t', 'ver_gcs_controller_minor'),
      _ExpectedField('uint8_t', 'ver_gcs_controller_patch'),
      _ExpectedField('uint8_t', 'ver_gcs_controller_preid'),
      _ExpectedField('uint8_t', 'ver_gcs_controller_build'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_run_sh_major'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_run_sh_minor'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_run_sh_patch'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_run_sh_preid'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_run_sh_build'),
      _ExpectedField('uint8_t', 'ver_flutter_gcs_service_major'),
      _ExpectedField('uint8_t', 'ver_flutter_gcs_service_minor'),
      _ExpectedField('uint8_t', 'ver_flutter_gcs_service_patch'),
      _ExpectedField('uint8_t', 'ver_flutter_gcs_service_preid'),
      _ExpectedField('uint8_t', 'ver_flutter_gcs_service_build'),
      _ExpectedField('uint8_t', 'ver_install_kiosk_service_sh_major'),
      _ExpectedField('uint8_t', 'ver_install_kiosk_service_sh_minor'),
      _ExpectedField('uint8_t', 'ver_install_kiosk_service_sh_patch'),
      _ExpectedField('uint8_t', 'ver_install_kiosk_service_sh_preid'),
      _ExpectedField('uint8_t', 'ver_install_kiosk_service_sh_build'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_image_meta_sh_major'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_image_meta_sh_minor'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_image_meta_sh_patch'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_image_meta_preid'),
      _ExpectedField('uint8_t', 'ver_gcs_docker_image_meta_sh_build'),
    ],
  ),
  'UGV_SYSTEM_INFO': _ExpectedMessage(
    id: 50001,
    payloadLength: 33,
    crcExtra: 22,
    fields: [
      _ExpectedField('uint8_t', 'health_status'),
      _ExpectedField('uint8_t', 'battery_soc'),
      _ExpectedField('uint8_t', 'vehicle_status'),
      _ExpectedField('int16_t', 'imu_roll'),
      _ExpectedField('int16_t', 'imu_pitch'),
      _ExpectedField('int16_t', 'gnss_heading'),
      _ExpectedField('int16_t', 'drive_distance'),
      _ExpectedField('int16_t', 'shortest_distance'),
      _ExpectedField('int32_t', 'gnss_lat'),
      _ExpectedField('int32_t', 'gnss_lon'),
      _ExpectedField('uint8_t', 'selected_cam'),
      _ExpectedField('uint8_t', 'home_location_status'),
      _ExpectedField('int32_t', 'home_lat'),
      _ExpectedField('int32_t', 'home_lon'),
      _ExpectedField('uint8_t', 'tilt_climb_limits'),
      _ExpectedField('uint8_t', 'ugv_alerts'),
    ],
  ),
  'HC_VERSION_INFO': _ExpectedMessage(
    id: 50002,
    payloadLength: 10,
    crcExtra: 143,
    fields: [
      _ExpectedField('uint8_t', 'target_system'),
      _ExpectedField('uint8_t', 'target_component'),
      _ExpectedField('uint32_t', 'sw_version'),
      _ExpectedField('uint32_t', 'sw_checksum'),
    ],
  ),
};

const _generated = <String, (int, int, int)>{
  'HEARTBEAT': (Heartbeat.msgId, Heartbeat.mavlinkEncodedLength, Heartbeat.crcExtra),
  'TIMESYNC': (Timesync.msgId, Timesync.mavlinkEncodedLength, Timesync.crcExtra),
  'MANUAL_CONTROL': (
    ManualControl.msgId,
    ManualControl.mavlinkEncodedLength,
    ManualControl.crcExtra,
  ),
  'COMMAND_LONG': (
    CommandLong.msgId,
    CommandLong.mavlinkEncodedLength,
    CommandLong.crcExtra,
  ),
  'GCS_SW_CONFIG_INFO': (
    GcsSwConfigInfo.msgId,
    GcsSwConfigInfo.mavlinkEncodedLength,
    GcsSwConfigInfo.crcExtra,
  ),
  'UGV_SYSTEM_INFO': (
    UgvSystemInfo.msgId,
    UgvSystemInfo.mavlinkEncodedLength,
    UgvSystemInfo.crcExtra,
  ),
  'HC_VERSION_INFO': (
    HcVersionInfo.msgId,
    HcVersionInfo.mavlinkEncodedLength,
    HcVersionInfo.crcExtra,
  ),
};

void main() {
  final xmlFile = File(
    '../scout-td0-mavlink-data-model-generator/message_definitions/v1.0/ugvcustom.xml',
  );

  late Map<String, _XmlMessage> xmlMessages;

  setUpAll(() {
    expect(
      xmlFile.existsSync(),
      isTrue,
      reason: 'ugvcustom.xml not found at ${xmlFile.absolute.path}',
    );
    xmlMessages = _parseXml(xmlFile.readAsStringSync());
    stderr.writeln(
      'GCS messages checked against ugvcustom.xml\n'
      'sent by GCS: HEARTBEAT, TIMESYNC, MANUAL_CONTROL, COMMAND_LONG, GCS_SW_CONFIG_INFO\n'
      'received by GCS: HEARTBEAT, TIMESYNC, UGV_SYSTEM_INFO',
    );
  });

  group('GCS messages in ugvcustom.xml', () {
    for (final name in _gcsMessageNames) {
      test(name, () {
        final expected = _expected[name]!;
        final xml = xmlMessages[name];
        final problems = <String>[];

        if (xml == null) {
          problems.add('missing from ugvcustom.xml');
        } else {
          if (xml.id != expected.id) {
            problems.add('id xml=${xml.id} expected=${expected.id}');
          }
          if (xml.payloadLength != expected.payloadLength) {
            problems.add(
              'description length xml=${xml.payloadLength} expected=${expected.payloadLength}',
            );
          }
          final wireLength = xml.fields.fold<int>(0, (n, f) => n + f.wireLength);
          if (wireLength != expected.payloadLength) {
            problems.add(
              'sum of field sizes=$wireLength expected=${expected.payloadLength}',
            );
          }
          if (!_sameFields(xml.fields, expected.fields)) {
            problems.add(
              'fields xml=[${xml.fields.map((f) => f.describe).join(', ')}] '
              'expected=[${expected.fields.map((f) => f.describe).join(', ')}]',
            );
          }
          final crc = _crcExtra(name, xml.fields);
          if (crc != expected.crcExtra) {
            problems.add('crc-extra from xml=$crc expected=${expected.crcExtra}');
          }
          final generated = _generated[name]!;
          if (generated.$1 != expected.id ||
              generated.$2 != expected.payloadLength ||
              generated.$3 != expected.crcExtra) {
            problems.add(
              'generated dart id=${generated.$1} len=${generated.$2} crc=${generated.$3}',
            );
          }
          if (xml.payloadLength != null && crc != generated.$3) {
            problems.add('generated crc ${generated.$3} disagrees with xml crc $crc');
          }
        }

        final ok = problems.isEmpty;
        final detail = ok
            ? 'id=${expected.id} len=${expected.payloadLength} crc=${expected.crcExtra} '
                'fields=${expected.fields.length}'
            : problems.join('; ');
        _log(ok, 'XML $name', detail);
        expect(ok, isTrue, reason: detail);
      });
    }
  });

  group('request/response encode-decode', () {
    test('HEARTBEAT frame round-trip', () async {
      final msg = Heartbeat(
        customMode: 0,
        type: 6,
        autopilot: 8,
        baseMode: 0,
        systemStatus: 3,
        mavlinkVersion: 3,
      );
      final parsed = await _roundTrip(msg) as Heartbeat;
      final ok = parsed.type == 6 &&
          parsed.autopilot == 8 &&
          parsed.systemStatus == 3 &&
          parsed.mavlinkVersion == 3 &&
          parsed.serialize().lengthInBytes == Heartbeat.mavlinkEncodedLength;
      _log(
        ok,
        'ROUNDTRIP HEARTBEAT',
        'GCS send/receive id=0 type=${parsed.type} autopilot=${parsed.autopilot} '
            'baseMode=${parsed.baseMode} systemStatus=${parsed.systemStatus} '
            'len=${parsed.serialize().lengthInBytes}',
      );
      expect(ok, isTrue);
    });

    test('TIMESYNC frame round-trip', () async {
      final msg = Timesync(
        tc1: 0,
        ts1: 0x1122334455667788,
        targetSystem: 1,
        targetComponent: 191,
      );
      final parsed = await _roundTrip(msg) as Timesync;
      final ok = parsed.tc1 == msg.tc1 &&
          parsed.ts1 == msg.ts1 &&
          parsed.targetSystem == 1 &&
          parsed.targetComponent == 191 &&
          parsed.serialize().lengthInBytes == Timesync.mavlinkEncodedLength;
      _log(
        ok,
        'ROUNDTRIP TIMESYNC',
        'tc1=${parsed.tc1} ts1=${parsed.ts1} '
            'target=${parsed.targetSystem}/${parsed.targetComponent} '
            'len=${parsed.serialize().lengthInBytes}',
      );
      expect(ok, isTrue);
    });

    test('MANUAL_CONTROL frame round-trip', () async {
      final msg = ManualControl(
        x: 1200,
        y: -800,
        z: 0,
        r: 0,
        buttons: 0x0003,
        target: 1,
        buttons2: 0x00F0,
        enabledExtensions: 0x3F,
        s: 10,
        t: -10,
        aux1: 1,
        aux2: 2,
        aux3: 3,
        aux4: 4,
        aux5: 5,
        aux6: 6,
      );
      final parsed = await _roundTrip(msg) as ManualControl;
      final ok = parsed.x == 1200 &&
          parsed.y == -800 &&
          parsed.target == 1 &&
          parsed.buttons == 0x0003 &&
          parsed.buttons2 == 0x00F0 &&
          parsed.enabledExtensions == 0x3F &&
          parsed.aux6 == 6 &&
          parsed.serialize().lengthInBytes == ManualControl.mavlinkEncodedLength;
      _log(
        ok,
        'ROUNDTRIP MANUAL_CONTROL',
        'x=${parsed.x} y=${parsed.y} target=${parsed.target} '
            'buttons=${parsed.buttons} aux6=${parsed.aux6} '
            'len=${parsed.serialize().lengthInBytes}',
      );
      expect(ok, isTrue);
    });

    test('COMMAND_LONG command ids round-trip', () async {
      const commands = <int, String>{
        400: 'GCS_ARM_COMMAND',
        176: 'GCS_ACT_LIM_COMMAND',
        31901: 'GCS_LIGHT_CONTROL_COMMAND',
        31902: 'GCS_CAM_VIEW_COMMAND',
        31904: 'GCS_REMOTE_EMERGENCY_COMMAND',
        31905: 'GCS_SET_TILT_LIM_COMMAND',
        179: 'GCS_SET_HOME_LOCATION_COMMAND',
      };

      for (final entry in commands.entries) {
        final msg = CommandLong(
          param1: 2,
          param2: 3,
          param3: 1,
          param4: 0,
          param5: 13.5,
          param6: 77.25,
          param7: 0,
          command: entry.key,
          targetSystem: 1,
          targetComponent: 191,
          confirmation: 0,
        );
        final parsed = await _roundTrip(msg) as CommandLong;
        final ok = parsed.command == entry.key &&
            parsed.targetSystem == 1 &&
            parsed.targetComponent == 191 &&
            parsed.param1 == 2 &&
            parsed.param2 == 3 &&
            parsed.param5 == 13.5 &&
            _payloadEq(parsed, msg);
        _log(
          ok,
          'ROUNDTRIP COMMAND_LONG ${entry.value}',
          'cmd=${parsed.command} target=${parsed.targetSystem}/${parsed.targetComponent} '
              'p1=${parsed.param1} p2=${parsed.param2} p5=${parsed.param5} '
              'len=${parsed.serialize().lengthInBytes}',
        );
        expect(ok, isTrue, reason: entry.value);
      }
    });

    test('UGV_SYSTEM_INFO frame round-trip', () async {
      final msg = UgvSystemInfo(
        healthStatus: 0x55,
        batterySoc: 75,
        vehicleStatus: 0x56,
        imuRoll: 200,
        imuPitch: -100,
        gnssHeading: 9000,
        driveDistance: 120,
        shortestDistance: 45,
        gnssLat: 130828500,
        gnssLon: 776234500,
        selectedCam: 0x25,
        homeLocationStatus: 1,
        homeLat: 130828500,
        homeLon: 776234500,
        tiltClimbLimits: 0x22,
        ugvAlerts: 0,
      );
      final parsed = await _roundTrip(msg) as UgvSystemInfo;
      final ok = parsed.healthStatus == 0x55 &&
          parsed.batterySoc == 75 &&
          parsed.gnssLat == 130828500 &&
          parsed.homeLocationStatus == 1 &&
          parsed.homeLat == msg.homeLat &&
          parsed.serialize().lengthInBytes == UgvSystemInfo.mavlinkEncodedLength;
      _log(
        ok,
        'ROUNDTRIP UGV_SYSTEM_INFO',
        'GCS receive id=50001 health=0x${parsed.healthStatus.toRadixString(16)} '
            'soc=${parsed.batterySoc} gnss=(${parsed.gnssLat}, ${parsed.gnssLon}) '
            'home=${parsed.homeLocationStatus} (${parsed.homeLat}, ${parsed.homeLon}) '
            'len=${parsed.serialize().lengthInBytes}',
      );
      expect(ok, isTrue);
    });

    test('GCS_SW_CONFIG_INFO decoded response', () async {
      final msg = _sampleSwConfig();
      final parsed = await _roundTrip(msg) as GcsSwConfigInfo;
      final response = _swConfigResponse(msg, parsed);
      final timestampOk = parsed.timestamp == msg.timestamp;
      final checksumsOk = _listEq(
            parsed.checksumGcsDockerImage,
            msg.checksumGcsDockerImage,
          ) &&
          _listEq(parsed.checksumGcsController, msg.checksumGcsController) &&
          _listEq(
            parsed.checksumGcsDockerRunSh,
            msg.checksumGcsDockerRunSh,
          ) &&
          _listEq(
            parsed.checksumFlutterGcsService,
            msg.checksumFlutterGcsService,
          ) &&
          _listEq(
            parsed.checksumInstallKioskServiceSh,
            msg.checksumInstallKioskServiceSh,
          ) &&
          _listEq(
            parsed.checksumGcsDockerImageMetaSh,
            msg.checksumGcsDockerImageMetaSh,
          );
      final versionsOk = parsed.verGcsDockerImageMajor == 2 &&
          parsed.verGcsControllerPatch == 4 &&
          parsed.verGcsDockerImageMetaShBuild == 9 &&
          parsed.serialize().lengthInBytes == GcsSwConfigInfo.mavlinkEncodedLength;
      final ok = timestampOk && checksumsOk && versionsOk;
      _log(ok, 'RESPONSE GCS_SW_CONFIG_INFO', response);
      expect(checksumsOk, isTrue, reason: response);
      expect(versionsOk, isTrue, reason: response);
      expect(
        parsed.timestamp,
        msg.timestamp,
        reason:
            'uint64 timestamp did not round-trip. '
            'ugvcustom decode adds the two uint32 halves instead of low + (high << 32).\n'
            '$response',
      );
    });

    test('HC_VERSION_INFO frame round-trip', () async {
      const swVersion = (1 << 24) | (4 << 16) | (2 << 8) | 2;
      final msg = HcVersionInfo(
        swVersion: swVersion,
        swChecksum: 0xA1B2C3D4,
        targetSystem: 1,
        targetComponent: 191,
      );
      final parsed = await _roundTrip(msg) as HcVersionInfo;
      final ok = parsed.swVersion == swVersion &&
          parsed.swChecksum == 0xA1B2C3D4 &&
          parsed.targetSystem == 1 &&
          parsed.targetComponent == 191 &&
          parsed.serialize().lengthInBytes == HcVersionInfo.mavlinkEncodedLength;
      _log(
        ok,
        'ROUNDTRIP HC_VERSION_INFO',
        'swVersion=0x${parsed.swVersion.toRadixString(16)} '
            'checksum=0x${parsed.swChecksum.toRadixString(16)} '
            'target=${parsed.targetSystem}/${parsed.targetComponent} '
            'len=${parsed.serialize().lengthInBytes}',
      );
      expect(ok, isTrue);
    });
  });
}

void _log(bool ok, String name, String detail) {
  stderr.writeln('[${ok ? 'PASS' : 'FAIL'}] $name — $detail');
}

String _swConfigResponse(GcsSwConfigInfo sent, GcsSwConfigInfo decoded) {
  String ver(int major, int minor, int patch, int preid, int build) =>
      '$major.$minor.$patch preid=$preid build=$build';
  String sum(List<int> bytes) => bytes.map((b) => b.toRadixString(16).padLeft(2, '0')).join();
  return 'id=${GcsSwConfigInfo.msgId} len=${decoded.serialize().lengthInBytes} '
      'crc=${GcsSwConfigInfo.crcExtra}\n'
      '  timestamp sent=${sent.timestamp} decoded=${decoded.timestamp}\n'
      '  docker ${ver(decoded.verGcsDockerImageMajor, decoded.verGcsDockerImageMinor, decoded.verGcsDockerImagePatch, decoded.verGcsDockerImagePreid, decoded.verGcsDockerImageBuild)}\n'
      '  controller ${ver(decoded.verGcsControllerMajor, decoded.verGcsControllerMinor, decoded.verGcsControllerPatch, decoded.verGcsControllerPreid, decoded.verGcsControllerBuild)}\n'
      '  docker_run_sh ${ver(decoded.verGcsDockerRunShMajor, decoded.verGcsDockerRunShMinor, decoded.verGcsDockerRunShPatch, decoded.verGcsDockerRunShPreid, decoded.verGcsDockerRunShBuild)}\n'
      '  flutter_gcs_service ${ver(decoded.verFlutterGcsServiceMajor, decoded.verFlutterGcsServiceMinor, decoded.verFlutterGcsServicePatch, decoded.verFlutterGcsServicePreid, decoded.verFlutterGcsServiceBuild)}\n'
      '  install_kiosk_service_sh ${ver(decoded.verInstallKioskServiceShMajor, decoded.verInstallKioskServiceShMinor, decoded.verInstallKioskServiceShPatch, decoded.verInstallKioskServiceShPreid, decoded.verInstallKioskServiceShBuild)}\n'
      '  docker_image_meta_sh ${ver(decoded.verGcsDockerImageMetaShMajor, decoded.verGcsDockerImageMetaShMinor, decoded.verGcsDockerImageMetaShPatch, decoded.verGcsDockerImageMetaPreid, decoded.verGcsDockerImageMetaShBuild)}\n'
      '  checksum_gcs_docker_image ${sum(decoded.checksumGcsDockerImage)}\n'
      '  checksum_gcs_controller ${sum(decoded.checksumGcsController)}\n'
      '  checksum_gcs_docker_run_sh ${sum(decoded.checksumGcsDockerRunSh)}\n'
      '  checksum_flutter_gcs_service ${sum(decoded.checksumFlutterGcsService)}\n'
      '  checksum_install_kiosk_service_sh ${sum(decoded.checksumInstallKioskServiceSh)}\n'
      '  checksum_gcs_docker_image_meta_sh ${sum(decoded.checksumGcsDockerImageMetaSh)}';
}

Future<MavlinkMessage> _roundTrip(MavlinkMessage message) async {
  final parser = MavlinkParser(MavlinkDialectUgvcustom());
  final first = parser.stream.first;
  final frame = MavlinkFrame.v2(7, 255, 190, message);
  parser.parse(frame.serialize());
  final parsed = await first.timeout(const Duration(seconds: 2));
  expect(parsed.message.mavlinkMessageId, message.mavlinkMessageId);
  return parsed.message;
}

GcsSwConfigInfo _sampleSwConfig() {
  List<int> sum(int seed) => List<int>.generate(32, (i) => (seed + i) & 0xFF);
  return GcsSwConfigInfo(
    timestamp: BigInt.from(1700000000000000),
    checksumGcsDockerImage: sum(1),
    checksumGcsController: sum(2),
    checksumGcsDockerRunSh: sum(3),
    checksumFlutterGcsService: sum(4),
    checksumInstallKioskServiceSh: sum(5),
    checksumGcsDockerImageMetaSh: sum(6),
    verGcsDockerImageMajor: 2,
    verGcsDockerImageMinor: 0,
    verGcsDockerImagePatch: 1,
    verGcsDockerImagePreid: 0,
    verGcsDockerImageBuild: 7,
    verGcsControllerMajor: 1,
    verGcsControllerMinor: 3,
    verGcsControllerPatch: 4,
    verGcsControllerPreid: 2,
    verGcsControllerBuild: 8,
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
    verGcsDockerImageMetaShBuild: 9,
  );
}

bool _payloadEq(MavlinkMessage a, MavlinkMessage b) {
  final left = _payload(a);
  final right = _payload(b);
  if (left.length != right.length) return false;
  for (var i = 0; i < left.length; i++) {
    if (left[i] != right[i]) return false;
  }
  return true;
}

Uint8List _payload(MavlinkMessage message) {
  final data = message.serialize();
  return Uint8List.sublistView(data, 0, data.lengthInBytes);
}

bool _listEq(List<int> a, List<int> b) {
  if (a.length != b.length) return false;
  for (var i = 0; i < a.length; i++) {
    if (a[i] != b[i]) return false;
  }
  return true;
}

bool _sameFields(List<_XmlField> xml, List<_ExpectedField> expected) {
  if (xml.length != expected.length) return false;
  for (var i = 0; i < xml.length; i++) {
    if (xml[i].type != expected[i].type ||
        xml[i].name != expected[i].name ||
        xml[i].extension != expected[i].extension) {
      return false;
    }
  }
  return true;
}

Map<String, _XmlMessage> _parseXml(String xml) {
  final messages = <String, _XmlMessage>{};
  final messageRe = RegExp(
    r'<message id="(\d+)" name="([A-Za-z0-9_]+)">([\s\S]*?)</message>',
  );
  final fieldRe = RegExp(r'<field type="([^"]+)" name="([^"]+)">');
  final lengthRe = RegExp(r'Payload length:\s*(\d+)\s*bytes');

  for (final match in messageRe.allMatches(xml)) {
    final body = match.group(3)!;
    final extAt = body.indexOf('<extensions');
    final fields = <_XmlField>[];
    for (final field in fieldRe.allMatches(body)) {
      final at = field.start;
      fields.add(
        _XmlField(
          field.group(1)!,
          field.group(2)!,
          extension: extAt != -1 && at > extAt,
        ),
      );
    }
    final lengthMatch = lengthRe.firstMatch(body);
    messages[match.group(2)!] = _XmlMessage(
      id: int.parse(match.group(1)!),
      payloadLength: lengthMatch == null ? null : int.parse(lengthMatch.group(1)!),
      fields: fields,
    );
  }
  return messages;
}

/// MAVLink crc-extra over base fields in wire order (largest type first).
int _crcExtra(String name, List<_XmlField> fields) {
  final base = fields.where((f) => !f.extension).toList();
  // Stable: equal sizes keep XML order (same rule as pymavlink).
  final ordered = base.asMap().entries.toList()
    ..sort((a, b) {
      final bySize = b.value.typeLength.compareTo(a.value.typeLength);
      if (bySize != 0) return bySize;
      return a.key.compareTo(b.key);
    });
  final orderedFields = ordered.map((e) => e.value);
  final crc = _CrcX25();
  crc.accumulateString('$name ');
  for (final field in orderedFields) {
    crc.accumulateString('${field.crcType} ');
    crc.accumulateString('${field.name} ');
    if (field.arrayLength > 0) {
      crc.accumulate(field.arrayLength);
    }
  }
  return (crc.value & 0xFF) ^ (crc.value >> 8);
}

class _ExpectedField {
  const _ExpectedField(this.type, this.name, {this.extension = false});
  final String type;
  final String name;
  final bool extension;
  String get describe => extension ? '$type $name (ext)' : '$type $name';
}

class _ExpectedMessage {
  const _ExpectedMessage({
    required this.id,
    required this.payloadLength,
    required this.crcExtra,
    required this.fields,
  });
  final int id;
  final int payloadLength;
  final int crcExtra;
  final List<_ExpectedField> fields;
}

class _XmlField {
  _XmlField(this.type, this.name, {required this.extension});
  final String type;
  final String name;
  final bool extension;

  String get describe => extension ? '$type $name (ext)' : '$type $name';

  String get baseType {
    final bracket = type.indexOf('[');
    final raw = bracket == -1 ? type : type.substring(0, bracket);
    if (raw == 'uint8_t_mavlink_version') return 'uint8_t';
    return raw;
  }

  String get crcType => baseType;

  int get arrayLength {
    final bracket = type.indexOf('[');
    if (bracket == -1) return 0;
    return int.parse(type.substring(bracket + 1, type.length - 1));
  }

  int get typeLength => switch (baseType) {
        'float' || 'int32_t' || 'uint32_t' => 4,
        'double' || 'int64_t' || 'uint64_t' => 8,
        'int16_t' || 'uint16_t' => 2,
        'char' || 'int8_t' || 'uint8_t' => 1,
        _ => throw StateError('unknown mavlink type $type'),
      };

  int get wireLength => arrayLength == 0 ? typeLength : arrayLength * typeLength;
}

class _XmlMessage {
  _XmlMessage({
    required this.id,
    required this.payloadLength,
    required this.fields,
  });
  final int id;
  final int? payloadLength;
  final List<_XmlField> fields;
}

class _CrcX25 {
  int _crc = 0xffff;

  void accumulate(int b) {
    var byte = b & 0xff;
    var tmp = byte ^ (_crc & 0xff);
    tmp &= 0xff;
    tmp ^= (tmp << 4) & 0xff;
    _crc = ((_crc >> 8) ^ ((tmp << 8) & 0xffff) ^ ((tmp << 3) & 0xffff) ^ (tmp >> 4)) &
        0xffff;
  }

  void accumulateString(String value) {
    for (final unit in value.codeUnits) {
      accumulate(unit);
    }
  }

  int get value => _crc & 0xffff;
}

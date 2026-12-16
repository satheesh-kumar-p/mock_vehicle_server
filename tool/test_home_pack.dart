import 'package:scout_mavlink_dart/scout_mavlink_dart.dart';

void main() {
  final msg = UgvSystemInfo(
    healthStatus: 0x55, // Battery/Motor/Sensor healthy, GNSS ON
    batterySoc: 75,
    vehicleStatus: 0x55, // Disarmed, Low limit, Speed mode, Operational
    imuRoll: 200,
    imuPitch: -100,
    gnssHeading: 9000,
    driveDistance: 120,
    shortestDistance: 45,
    gnssLat: 130828500,
    gnssLon: 776234500,
    selectedCam: 0x25, // Single, Front, Day
    homeLocationStatus: 1, // Set
    homeLat: 130828500,
    homeLon: 776234500,
    tiltClimbLimits: 0x22, // 10 deg side tilt, 10 deg max climb
    ugvAlerts: 0,
  );
  final bytes = msg.serialize();
  print('len=${bytes.lengthInBytes}');
  final parsed = UgvSystemInfo.parse(bytes);
  print(
    'parsed homeStatus=${parsed.homeLocationStatus} '
    'homeLat=${parsed.homeLat} homeLon=${parsed.homeLon} '
    'gnssLat=${parsed.gnssLat} gnssLon=${parsed.gnssLon}',
  );
}

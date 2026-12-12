import 'package:flutter_test/flutter_test.dart';
import 'package:surveillance_dashboard/main.dart';

void main() {
  final now = DateTime(2026, 12, 8);
  final old = now.subtract(const Duration(minutes: 2));
  test('Static data remains available while event topics wait for messages', () {
    for (final topic in ['/map', '/goal_pose', '/planned_path', '/smoothed_path']) {
      expect(topicStatus(topic, old, now, true), 'AVAILABLE');
      expect(topicStatus(topic, null, now, true), 'WAITING');
    }
  });
  test('Live streams expire and activity becomes idle', () {
    expect(topicStatus('/dashboard_camera/image/compressed', old, now, true), 'DELAYED');
    expect(topicStatus('/person_activity', old, now, true), 'IDLE');
    expect(topicStatus('/person_activity', now, now, true), 'LIVE');
    expect(topicStatus('/map', old, now, false), 'DISCONNECTED');
  });
}

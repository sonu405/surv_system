import 'dart:ui';

import 'package:flutter_test/flutter_test.dart';
import 'package:surveillance_dashboard/main.dart';

void main() {
  test('map goals use ROS row order and accept only free cells', () {
    final painter = OccupancyPainter({
      'info': {
        'width': 2,
        'height': 2,
        'resolution': 0.5,
        'origin': {'position': {'x': -1.0, 'y': 2.0}},
      },
      'data': [0, 100, -1, 0],
    }, null, null, null);
    const viewport = Size(300, 200);

    expect(painter.goalAt(const Offset(100, 150), viewport), const Offset(-0.75, 2.25));
    expect(painter.goalAt(const Offset(200, 50), viewport), const Offset(-0.25, 2.75));
    expect(painter.goalAt(const Offset(200, 150), viewport), isNull);
    expect(painter.goalAt(const Offset(100, 50), viewport), isNull);
    expect(painter.goalAt(const Offset(49, 50), viewport), isNull);
  });

  test('live person and target updates independently repaint the map', () {
    final map = <String, dynamic>{};
    final previous = OccupancyPainter(map, null, null, null);
    expect(OccupancyPainter(map, null, null, null).shouldRepaint(previous), isFalse);
    expect(OccupancyPainter(map, null, null, null, person: const Offset(2, 3))
        .shouldRepaint(previous), isTrue);
    expect(OccupancyPainter(map, null, null, null, goal: const Offset(4, 5))
        .shouldRepaint(previous), isTrue);
  });
}

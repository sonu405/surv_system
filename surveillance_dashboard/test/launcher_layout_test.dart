import 'dart:async';
import 'dart:convert';
import 'dart:io';

import 'package:flutter/widgets.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart' show TextField;
import 'package:surveillance_dashboard/main.dart';
import 'package:web_socket_channel/web_socket_channel.dart';

class _MissingWorkspaceFile extends Fake implements File {
  @override
  Future<bool> exists() async => false;
}

class _BridgeSink extends Fake implements WebSocketSink {
  final requests = <Map<String, dynamic>>[];

  @override
  void add(dynamic data) {
    requests.add(jsonDecode(data as String) as Map<String, dynamic>);
  }

  @override
  Future<void> close([int? closeCode, String? closeReason]) async {}
}

class _BridgeChannel extends Fake implements WebSocketChannel {
  final incoming = StreamController<dynamic>();

  @override
  final _BridgeSink sink = _BridgeSink();

  @override
  Future<void> get ready async {}

  @override
  Stream<dynamic> get stream => incoming.stream;

  void reply(Map<String, dynamic> request, Map<String, dynamic> values) {
    incoming.add(jsonEncode({
      'op': 'service_response',
      'id': request['id'],
      'result': true,
      'values': values,
    }));
  }

  void publish(String topic, Map<String, dynamic> message) {
    incoming.add(jsonEncode({'op': 'publish', 'topic': topic, 'msg': message}));
  }
}

class _UnresponsiveBridgeSink extends _BridgeSink {
  @override
  Future<void> close([int? closeCode, String? closeReason]) =>
      Completer<void>().future;
}

class _UnavailableBridgeChannel extends Fake implements WebSocketChannel {
  @override
  final WebSocketSink sink = _UnresponsiveBridgeSink();

  @override
  Future<void> get ready async => throw const SocketException('Connection refused');
}

void main() {
  testWidgets('Reconnect succeeds after a failed startup socket hangs on close',
      (tester) async {
    final unavailable = _UnavailableBridgeChannel();
    final online = _BridgeChannel();
    var attempts = 0;

    await IOOverrides.runZoned(() async {
      await tester.pumpWidget(SurveillanceDashboard(
          connect: (_) => attempts++ == 0 ? unavailable : online));
      await tester.pump();
      expect(find.text('RECONNECTING'), findsOneWidget);

      await tester.tap(find.byTooltip('Reconnect WebSocket'));
      await tester.pump();
      expect(find.text('ROSBRIDGE ONLINE'), findsOneWidget);
      expect(online.sink.requests.any((request) =>
          request['op'] == 'subscribe' && request['topic'] == '/person_activity'),
          isTrue);
      expect(tester.takeException(), isNull);
      await tester.pumpWidget(const SizedBox.shrink());
      unawaited(online.incoming.close());
    }, createFile: (_) => _MissingWorkspaceFile());
  });

  testWidgets('Camera page switches all four feeds and streams extra views on demand', (tester) async {
    await tester.binding.setSurfaceSize(const Size(1100, 720));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final channel = _BridgeChannel();
    const overhead = 'iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAIAAACQd1PeAAAADElEQVR4nGMQ0bABAADMAHm9FcOvAAAAAElFTkSuQmCC';
    const robot = 'iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAIAAACQd1PeAAAADElEQVR4nGM4wSUHAAKOAPGpWvKOAAAAAElFTkSuQmCC';
    Map<String, dynamic> cameraSubscription(String topic) =>
        channel.sink.requests.lastWhere((request) => request['topic'] == topic);
    void expectFrame(String encoded) {
      final image = tester.widget<Image>(find.byType(Image));
      expect((image.image as MemoryImage).bytes, base64Decode(encoded));
    }

    await IOOverrides.runZoned(() async {
      await tester.pumpWidget(SurveillanceDashboard(connect: (_) => channel));
      await tester.pump();
      await tester.tap(find.text('Camera'));
      await tester.pump();
      const extraTopics = {robotCameraTopic, southwestCameraTopic, southeastCameraTopic};
      expect(channel.sink.requests.any((request) => extraTopics.contains(request['topic'])), isFalse);
      channel.publish(surveillanceCameraTopic, {'data': overhead});
      await tester.pump();
      expectFrame(overhead);

      await tester.tap(find.text('Robot camera'));
      await tester.pump();
      expect(cameraSubscription(robotCameraTopic)['op'], 'subscribe');
      expect(find.textContaining('Waiting for the TurtleBot camera'), findsOneWidget);
      channel.publish(robotCameraTopic, {'data': robot});
      await tester.pump();
      expectFrame(robot);
      expect(find.text('LIVE FEED'), findsOneWidget);

      await tester.tap(find.text('Map'));
      await tester.pump();
      expect(cameraSubscription(robotCameraTopic)['op'], 'unsubscribe');
      await tester.tap(find.text('Camera'));
      await tester.pump();
      expect(cameraSubscription(robotCameraTopic)['op'], 'subscribe');
      expect(find.textContaining('Waiting for the TurtleBot camera'), findsOneWidget);

      await tester.tap(find.text('Southwest shed'));
      await tester.pump();
      expect(cameraSubscription(robotCameraTopic)['op'], 'unsubscribe');
      expect(cameraSubscription(southwestCameraTopic)['op'], 'subscribe');
      channel.publish(southwestCameraTopic, {'data': overhead});
      await tester.pump();
      expectFrame(overhead);

      await tester.tap(find.text('Southeast building'));
      await tester.pump();
      expect(cameraSubscription(southwestCameraTopic)['op'], 'unsubscribe');
      expect(cameraSubscription(southeastCameraTopic)['op'], 'subscribe');
      channel.publish(southeastCameraTopic, {'data': robot});
      channel.publish(southwestCameraTopic, {'data': overhead});
      await tester.pump();
      expectFrame(robot);

      await tester.tap(find.text('Overhead camera'));
      await tester.pump();
      expect(cameraSubscription(southeastCameraTopic)['op'], 'unsubscribe');
      expectFrame(overhead);
      expect(tester.takeException(), isNull);

      await tester.pumpWidget(const SizedBox.shrink());
      unawaited(channel.incoming.close());
    }, createFile: (_) => _MissingWorkspaceFile());
  });

  testWidgets('Launcher lays out its console in a scrolling page', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(900, 720));
    addTearDown(() => tester.binding.setSurfaceSize(null));

    // A missing ROS setup script opens the Launcher without starting processes.
    await IOOverrides.runZoned(() async {
      await tester.pumpWidget(const SurveillanceDashboard());
      await tester.pump();

      final launcher = find.byType(SingleChildScrollView);
      expect(
        find.descendant(of: launcher, matching: find.byType(ListView)),
        findsOneWidget,
      );
      expect(find.text('Process launcher'), findsOneWidget);
      expect(tester.takeException(), isNull);

      await tester.binding.setSurfaceSize(const Size(800, 500));
      await tester.pump();
      await tester.drag(launcher, const Offset(0, -600));
      await tester.pumpAndSettle();

      final log = find.textContaining('Repository not found:');
      expect(log.hitTestable(), findsOneWidget);
      expect(tester.takeException(), isNull);

      await tester.binding.setSurfaceSize(const Size(900, 720));
      await tester.pump();
      for (final page in ['Overview', 'Camera', 'YOLO', 'Map', 'Activity', 'Status']) {
        final navigation = find.text(page).last;
        await tester.ensureVisible(navigation);
        await tester.tap(navigation);
        await tester.pump();
        expect(tester.takeException(), isNull, reason: '$page layout');
        if (page == 'Map') {
          expect(find.text('Robot speed limit (m/s)'), findsOneWidget);
          expect(tester.widget<TextField>(find.byType(TextField)).enabled, isFalse);
        }
      }
      await tester.binding.setSurfaceSize(const Size(1280, 720));
      await tester.pump();
      expect(tester.takeException(), isNull, reason: 'Desktop navigation layout');

      await tester.pumpWidget(const SizedBox.shrink());
      // Let the startup WebSocket attempt time out after disposing the app.
      await tester.pump(const Duration(seconds: 4));
    }, createFile: (_) => _MissingWorkspaceFile());
  });

  testWidgets('YOLO page shows one Kalman position and its contributing cameras', (tester) async {
    await tester.binding.setSurfaceSize(const Size(1500, 850));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final channel = _BridgeChannel();
    await IOOverrides.runZoned(() async {
      await tester.pumpWidget(SurveillanceDashboard(connect: (_) => channel));
      await tester.pump();
      await tester.tap(find.text('YOLO'));
      channel.publish('/person_map', {
        'header': {'frame_id': 'map'},
        'point': {'x': 8.3, 'y': 3.6},
      });
      channel.publish('/person_track/cameras', {'data': 'cam_pillar_north, cam_building_se'});
      channel.publish('/person_activity', {'data': 'Staying'});
      await tester.pumpAndSettle();
      expect(find.text('Kalman track (8.30, 3.60) m'), findsOneWidget);
      expect(find.text('Contributing cameras · Overhead, Southeast building'), findsOneWidget);
      await tester.pumpWidget(const SizedBox.shrink());
      unawaited(channel.incoming.close());
    }, createFile: (_) => _MissingWorkspaceFile());
  });

  testWidgets('Speed entry accepts values above the old limit and waits for confirmation', (tester) async {
    await tester.binding.setSurfaceSize(const Size(1100, 720));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final channel = _BridgeChannel();
    await IOOverrides.runZoned(() async {
      await tester.pumpWidget(SurveillanceDashboard(connect: (_) => channel));
      await tester.pump();
      await tester.tap(find.text('Map').last);
      await tester.pump(const Duration(seconds: 2));
      final get = channel.sink.requests.lastWhere((msg) =>
          msg['service'] == '/mpc_path_follower/get_parameters');
      channel.reply(get, {
        'values': [
          {'type': 3, 'double_value': 0.35},
          {'type': 3, 'double_value': 0.5},
        ],
      });
      await tester.pump();
      expect(find.text('Selected limit 0.35 m/s'), findsOneWidget);

      final speedField = find.byType(TextField);
      await tester.enterText(speedField, '-1');
      await tester.pump();
      expect(find.text('Enter a finite speed of 0 or more.'), findsOneWidget);
      await tester.enterText(speedField, '0.8');
      await tester.pump();
      await tester.tap(find.text('Apply speed'));
      await tester.pump();
      final set = channel.sink.requests.lastWhere((msg) =>
          msg['service'] == '/mpc_path_follower/set_parameters_atomically');
      final parameter = (set['args']['parameters'] as List).single as Map;
      expect(parameter['name'], 'speed_limit');
      final requestSpeed = parameter['value']['double_value'] as double;
      expect(requestSpeed, 0.8);
      expect(find.text('Selected limit 0.35 m/s'), findsOneWidget);

      channel.reply(set, {'result': {'successful': true}});
      await tester.pump();
      expect(find.text('Selected limit 0.8 m/s'), findsOneWidget);
      expect(find.text('Drive limit 0.50 m/s'), findsOneWidget);
      channel.publish('/odom', {'twist': {'twist': {'linear': {'x': 0.29}}}});
      await tester.pump();
      expect(find.text('Measured 0.29 m/s'), findsOneWidget);

      channel.publish('$robotController/state', {'data': 'goal_reached'});
      channel.publish('/odom', {'twist': {'twist': {'linear': {'x': 0.0}}}});
      await tester.pump();
      expect(find.text('Goal reached. Set a new goal to move again.'), findsOneWidget);
      expect(find.text('Measured 0.00 m/s'), findsOneWidget);

      channel.publish('/surveillance_cycle/state', {'data': 'waiting_second'});
      await tester.pumpAndSettle();
      expect(find.text('Waiting for the person to walk to the second stop and stand still.'),
          findsOneWidget);
      expect(find.text('Goal reached. Set a new goal to move again.'), findsNothing);
      await tester.pumpWidget(const SizedBox.shrink());
      unawaited(channel.incoming.close());
      await tester.pump();
    }, createFile: (_) => _MissingWorkspaceFile());
  });

  testWidgets('Live person coordinates update independently of the navigation goal', (tester) async {
    final channel = _BridgeChannel();
    await IOOverrides.runZoned(() async {
      await tester.pumpWidget(SurveillanceDashboard(connect: (_) => channel));
      await tester.pump();
      await tester.tap(find.text('Map').last);
      await tester.pump();

      const header = {'frame_id': 'map'};
      channel.publish('/goal_pose', {
        'header': header,
        'pose': {'position': {'x': 6.5, 'y': 4.0}},
      });
      channel.publish('/person_map', {
        'header': header,
        'point': {'x': 7.5, 'y': 4.5},
      });
      await tester.pump();
      expect(find.textContaining('Live person (7.50, 4.50)'), findsOneWidget);

      channel.publish('/person_map', {
        'header': header,
        'point': {'x': 8.1, 'y': 3.6},
      });
      await tester.pump();
      expect(find.textContaining('Live person (8.10, 3.60)'), findsOneWidget);
      expect(find.textContaining('Last navigation goal (6.50, 4.00)'), findsOneWidget);

      await tester.pumpWidget(const SizedBox.shrink());
      unawaited(channel.incoming.close());
      await tester.pump();
    }, createFile: (_) => _MissingWorkspaceFile());
  });

  testWidgets('Map page recovers when rosbridge misses the retained map', (tester) async {
    await tester.binding.setSurfaceSize(const Size(1100, 720));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final channel = _BridgeChannel();
    await IOOverrides.runZoned(() async {
      await tester.pumpWidget(SurveillanceDashboard(connect: (_) => channel));
      await tester.pump();
      await tester.tap(find.text('Map').last);
      await tester.pump(const Duration(seconds: 6));

      final mapRequests = channel.sink.requests.where((msg) => msg['service'] == '/map_server/map');
      final first = mapRequests.single;
      channel.reply(first, {'map': {'info': {'width': 0, 'height': 0}, 'data': []}});
      await tester.pump();
      await tester.pump(const Duration(seconds: 6));
      final second = mapRequests.last;
      expect(second['id'], isNot(first['id']));
      expect(find.textContaining('Waiting for the map publisher'), findsOneWidget);

      channel.reply(second, {
        'map': {
          'header': {'frame_id': 'map'},
          'info': {'width': 3, 'height': 2, 'resolution': 0.05},
          'data': [0, 0, 100, 0, 0, -1],
        },
      });
      await tester.pumpAndSettle();
      expect(find.textContaining('Waiting for the map publisher'), findsNothing);
      expect(find.byWidgetPredicate((widget) =>
          widget is CustomPaint && widget.painter is OccupancyPainter), findsOneWidget);
      final requestCount = mapRequests.length;
      await tester.pump(const Duration(seconds: 12));
      expect(mapRequests.length, requestCount);

      await tester.pumpWidget(const SizedBox.shrink());
      unawaited(channel.incoming.close());
      await tester.pump();
    }, createFile: (_) => _MissingWorkspaceFile());
  });

  testWidgets('Map sends a separate person goal and shows placement progress', (tester) async {
    await tester.binding.setSurfaceSize(const Size(1100, 720));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final channel = _BridgeChannel();
    await IOOverrides.runZoned(() async {
      await tester.pumpWidget(SurveillanceDashboard(connect: (_) => channel));
      await tester.pump();
      await tester.tap(find.text('Map').last);
      const header = {'frame_id': 'map'};
      channel.publish('/map', {
        'header': header,
        'info': {'width': 4, 'height': 4, 'resolution': 1.0},
        'data': List<int>.filled(16, 0),
      });
      channel.publish('/amcl_pose', {'header': header});
      channel.publish('/surveillance/person/map_pose', {
        'header': header, 'point': {'x': 1.5, 'y': 1.5},
      });
      await tester.pumpAndSettle();
      expect(find.textContaining('Gazebo person (1.50, 1.50)'), findsOneWidget);
      expect(find.text('Reset simulation'), findsOneWidget);

      await tester.tap(find.text('Move person'));
      await tester.pump();
      final map = find.byWidgetPredicate((widget) =>
          widget is CustomPaint && widget.painter is OccupancyPainter);
      await tester.tap(map);
      await tester.pump();
      final command = channel.sink.requests.singleWhere(
          (msg) => msg['op'] == 'publish' && msg['topic'] == '/manual_person_goal');
      expect(command['msg']['header']['frame_id'], 'map');
      expect(command['msg']['pose']['position']['x'], isA<num>());
      expect(channel.sink.requests.where(
          (msg) => msg['op'] == 'publish' && msg['topic'] == '/manual_goal_pose'), isEmpty);
      expect(find.text('Checking the person destination…'), findsOneWidget);

      channel.publish('/surveillance_cycle/state', {'data': 'person_walking'});
      channel.publish('/surveillance_cycle/person_status', {'data': 'The person is walking. The robot is waiting.'});
      await tester.pumpAndSettle();
      expect(find.text('The person is walking. The robot is waiting.'), findsOneWidget);
      expect(tester.takeException(), isNull);

      await tester.pumpWidget(const SizedBox.shrink());
      unawaited(channel.incoming.close());
    }, createFile: (_) => _MissingWorkspaceFile());
  });

  testWidgets('Reset robot clears the displayed goal after ROS confirms the reset', (tester) async {
    await tester.binding.setSurfaceSize(const Size(1100, 720));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final channel = _BridgeChannel();
    await IOOverrides.runZoned(() async {
      await tester.pumpWidget(SurveillanceDashboard(connect: (_) => channel));
      await tester.pump();
      await tester.tap(find.text('Map').last);
      const header = {'frame_id': 'map'};
      const goal = {'header': header, 'pose': {'position': {'x': 2.0, 'y': 1.0}}};
      channel.publish('/map', {
        'header': header,
        'info': {'width': 3, 'height': 2, 'resolution': 0.05},
        'data': [0, 0, 0, 0, 0, 0],
      });
      channel.publish('/amcl_pose', {'header': header});
      channel.publish('/goal_pose', goal);
      await tester.pumpAndSettle();
      await tester.tap(find.text('Reset robot'));
      await tester.pump();
      expect(find.text('Resetting robot…'), findsOneWidget);
      expect(find.textContaining('Last navigation goal (2.00, 1.00)'), findsOneWidget);
      final reset = channel.sink.requests.singleWhere((msg) => msg['service'] == '/reset_robot');

      channel.reply(reset, {'success': true, 'message': 'Robot reset.'});
      await tester.pumpAndSettle();
      expect(find.text('Reset robot'), findsOneWidget);
      expect(find.text('Robot reset.'), findsOneWidget);
      expect(find.textContaining('Last navigation goal'), findsNothing);
      channel.publish('/goal_pose', goal);
      await tester.pumpAndSettle();
      expect(find.textContaining('Last navigation goal'), findsNothing);

      await tester.pumpWidget(const SizedBox.shrink());
      unawaited(channel.incoming.close());
      await tester.pump();
    }, createFile: (_) => _MissingWorkspaceFile());
  });
}

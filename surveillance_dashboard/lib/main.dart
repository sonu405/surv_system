import 'dart:async';
import 'dart:convert';
import 'dart:io';
import 'dart:ui' show AppExitResponse;
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:material_ui/material_ui.dart';
import 'package:web_socket_channel/web_socket_channel.dart';

void main() => runApp(const SurveillanceDashboard());

const bg = Color(0xFFF3F5FA);
const panel = Color(0xFFFFFFFF);
const panelAlt = Color(0xFFE9EDF6);
const edge = Color(0xFFDDE3EE);
const ink = Color(0xFF19243B);
const muted = Color(0xFF64748B);
const mint = Color(0xFF4F46E5);
const yellow = Color(0xFF996100);
const red = Color(0xFFCE394F);
const sky = Color(0xFF007E9E);
const smoothRouteColor = Color(0xFF137A52);
const personMarkColor = Color(0xFF9A5600);
const robotController = '/mpc_path_follower';
const surveillanceCameraTopic = '/dashboard_camera/image/compressed';
const robotCameraTopic = '/rgbd_camera/image/compressed';
const southwestCameraTopic = '/cam_shed_sw/image/compressed';
const southeastCameraTopic = '/cam_building_se/image/compressed';
const _onDemandCameraTopics = {robotCameraTopic, southwestCameraTopic, southeastCameraTopic};
const _cameraPageIndex = 2;
const _personCommandTopic = '/manual_person_goal';
const _personApproachTopic = '/person_approach_goal';
const _actorMapTopic = '/surveillance/person/map_pose';
const _personStatusTopic = '/surveillance_cycle/person_status';
const _trackCameraTopic = '/person_track/cameras';
const _trackCameraLabels = {
  'cam_pillar_north': 'Overhead',
  'cam_shed_sw': 'Southwest shed',
  'cam_building_se': 'Southeast building',
  'robot': 'TurtleBot',
};

enum _MapSelection { none, robot, person }

enum _CameraView {
  overhead('Overhead camera', 'Overhead surveillance camera', surveillanceCameraTopic),
  robot('Robot camera', 'TurtleBot 4 front camera', robotCameraTopic),
  southwest('Southwest shed', 'Arena view from the southwest shed', southwestCameraTopic),
  southeast('Southeast building', 'Arena view from the southeast building', southeastCameraTopic);

  const _CameraView(this.label, this.description, this.topic);

  final String label;
  final String description;
  final String topic;
}

const topicTypes = {
  surveillanceCameraTopic: 'sensor_msgs/msg/CompressedImage',
  robotCameraTopic: 'sensor_msgs/msg/CompressedImage',
  southwestCameraTopic: 'sensor_msgs/msg/CompressedImage',
  southeastCameraTopic: 'sensor_msgs/msg/CompressedImage',
  '/person_activity': 'std_msgs/msg/String',
  '/person_map': 'geometry_msgs/msg/PointStamped',
  _trackCameraTopic: 'std_msgs/msg/String',
  '/goal_pose': 'geometry_msgs/msg/PoseStamped',
  '/manual_goal_pose': 'geometry_msgs/msg/PoseStamped',
  _personApproachTopic: 'geometry_msgs/msg/PoseStamped',
  _actorMapTopic: 'geometry_msgs/msg/PointStamped',
  _personStatusTopic: 'std_msgs/msg/String',
  '/map': 'nav_msgs/msg/OccupancyGrid',
  '/amcl_pose': 'geometry_msgs/msg/PoseWithCovarianceStamped',
  '/odom': 'nav_msgs/msg/Odometry',
  '$robotController/state': 'std_msgs/msg/String',
  '/surveillance_cycle/state': 'std_msgs/msg/String',
  '/planned_path': 'nav_msgs/msg/Path',
  '/smoothed_path': 'nav_msgs/msg/Path',
  '/yolo/annotated/compressed': 'sensor_msgs/msg/CompressedImage',
};
final topics = topicTypes.keys.toList(growable: false);

const retainedTopics = {
  '/map', '/planned_path', '/smoothed_path', '$robotController/state', '/surveillance_cycle/state',
};

const topicDescriptions = {
  surveillanceCameraTopic: 'Live surveillance camera',
  robotCameraTopic: 'TurtleBot 4 front camera, streamed from the Camera page',
  southwestCameraTopic: 'Southwest shed camera, streamed from the Camera page',
  southeastCameraTopic: 'Southeast building camera, streamed from the Camera page',
  '/person_activity': 'Published when a person is detected',
  '/person_map': 'Kalman-filtered person position in map coordinates',
  _trackCameraTopic: 'Cameras contributing to the person track',
  '/goal_pose': 'Latest robot navigation target from YOLO or the map control',
  '/manual_goal_pose': 'Latest goal selected on the navigation map',
  _personApproachTopic: 'Latest robot approach to a manually placed person',
  _actorMapTopic: 'Position of the person in Gazebo',
  _personStatusTopic: 'Person placement updates',
  '/map': 'Static map retained for navigation',
  '/amcl_pose': 'Last AMCL estimate; updates as the robot moves',
  '/odom': 'Measured robot motion',
  '$robotController/state': 'Route follower state',
  '/surveillance_cycle/state': 'Automatic person visits and return to spawn',
  '/planned_path': 'Latest route from the localized robot to the navigation goal',
  '/smoothed_path': 'Latest route sent to the robot controller',
  '/yolo/annotated/compressed': 'Camera frames with YOLO detections',
};

String topicStatus(String topic, DateTime? seen, DateTime now, bool connected) {
  if (!connected) return 'DISCONNECTED';
  if (topic == '/amcl_pose') return seen == null ? 'WAITING' : 'LOCALIZED';
  if (retainedTopics.contains(topic) || topic == '/goal_pose') {
    return seen == null ? 'WAITING' : 'AVAILABLE';
  }
  if (seen != null && now.difference(seen) < const Duration(seconds: 5)) {
    return 'LIVE';
  }
  if (topic == '/person_activity') return 'IDLE';
  return seen == null ? 'WAITING' : 'DELAYED';
}

const pages = <(String, IconData)>[
  ('Overview', Icons.space_dashboard_rounded),
  ('Launcher', Icons.terminal_rounded),
  ('Camera', Icons.videocam_rounded),
  ('YOLO', Icons.visibility_rounded),
  ('Map', Icons.map_rounded),
  ('Activity', Icons.insights_rounded),
  ('Status', Icons.monitor_heart_rounded),
];

const services = <String, String>{
  'rosbridge': 'ROSBridge WebSocket',
  'simulation': 'Gazebo + TurtleBot4 + YOLO',
};

class ActivityEntry {
  final DateTime at;
  final String label;
  const ActivityEntry(this.at, this.label);
}

class SurveillanceDashboard extends StatefulWidget {
  const SurveillanceDashboard({super.key, this.connect = WebSocketChannel.connect});

  final WebSocketChannel Function(Uri) connect;

  @override
  State<SurveillanceDashboard> createState() => _SurveillanceDashboardState();
}

class _SurveillanceDashboardState extends State<SurveillanceDashboard>
    with WidgetsBindingObserver {
  final _messengerKey = GlobalKey<ScaffoldMessengerState>();
  int _page = 0;
  String _connection = 'Disconnected';
  String _selectedLog = 'simulation';
  bool _startingAll = false;
  int _launchGeneration = 0;
  bool _stoppingAll = false;
  bool _resettingSimulation = false;
  bool _autoStart = true;
  bool _connecting = false;
  WebSocketChannel? _channel;
  StreamSubscription<dynamic>? _wsSubscription;
  Timer? _ticker;
  Timer? _mapRetry;
  String? _mapRequestId;
  int _mapRequestCount = 0;
  String? _resetRequestId;
  int _resetRequestCount = 0;
  Timer? _resetTimeout;
  bool _awaitingManualGoal = false;
  DateTime? _lastConnectionTry;
  DateTime? _lastActivitySubscribe;
  DateTime? _lastSpeedQuery;
  Timer? _speedReplyTimeout;
  int _speedRequestCount = 0;
  String? _speedRequestId;
  double? _pendingSpeed;
  double? _activeSpeedLimit;
  double? _driveSpeedLimit;
  double? _measuredSpeed;
  String? _navigationState;
  String? _cycleState;
  final _speedInput = TextEditingController();
  String? _speedError;

  final _lastSeen = <String, DateTime>{};
  final _activity = <ActivityEntry>[];
  Uint8List? _camera;
  Uint8List? _onDemandCameraFrame;
  _CameraView _cameraView = _CameraView.overhead;
  Uint8List? _annotated;
  Map<String, dynamic>? _map;
  Map<String, dynamic>? _amcl;
  Map<String, dynamic>? _planned;
  Map<String, dynamic>? _smoothed;
  Offset? _personOnMap;
  String? _trackCameras;
  Offset? _actorOnMap;
  String? _personStatus;
  Offset? _navigationGoal;
  _MapSelection _mapSelection = _MapSelection.none;

  final _processes = <String, Process>{};
  final _states = <String, String>{for (final key in services.keys) key: 'Stopped'};
  final _logs = <String, List<String>>{for (final key in services.keys) key: []};
  final _logSubscriptions = <StreamSubscription<String>>[];

  late String _repoPath;
  String get _home => Platform.environment['HOME'] ?? '/home/hamza';
  String? get _onDemandCameraTopic =>
      _page == _cameraPageIndex && _cameraView != _CameraView.overhead ? _cameraView.topic : null;
  bool get _personWalking => _cycleState == 'person_preparing' || _cycleState == 'person_walking';
  bool get _canResetSimulation => _processes.containsKey('simulation') &&
      !_startingAll && !_stoppingAll && !_resettingSimulation && _resetRequestId == null;

  @override
  void initState() {
    super.initState();
    WidgetsBinding.instance.addObserver(this);
    final configuredWorkspace = Platform.environment['SURVEILLANCE_ROS_WORKSPACE'];
    _repoPath = configuredWorkspace != null && configuredWorkspace.isNotEmpty
        ? configuredWorkspace
        : '$_home/Surv_System_IOT';
    _ticker = Timer.periodic(const Duration(seconds: 2), (_) {
      if (!mounted) return;
      if (_connection != 'Connected') {
        final last = _lastConnectionTry;
        if (_connection != 'Port in use' &&
            (last == null || DateTime.now().difference(last).inSeconds >= 4)) {
          unawaited(_connect());
        }
      } else {
        _requestActivitySubscription();
        _pollSpeedLimit();
      }
      setState(() {});
    });
    _mapRetry = Timer.periodic(const Duration(seconds: 6), (_) => _requestMap());
    WidgetsBinding.instance.addPostFrameCallback((_) {
      if (_autoStart) {
        unawaited(_startAll());
      } else {
        unawaited(_connect());
      }
    });
  }

  @override
  Future<AppExitResponse> didRequestAppExit() async {
    await _stopAll();
    return AppExitResponse.exit;
  }

  void _log(String key, String message) {
    if (!mounted) return;
    final lines = _logs[key]!;
    lines.add('${_clock(DateTime.now())}  $message');
    if (lines.length > 350) lines.removeRange(0, lines.length - 350);
    // The 2-second UI ticker keeps logs updated without rebuilding on every Gazebo line.
  }

  String _clock(DateTime time) =>
      '${time.hour.toString().padLeft(2, '0')}:'
      '${time.minute.toString().padLeft(2, '0')}:'
      '${time.second.toString().padLeft(2, '0')}';

  // env.sh supplies the ROS and Gazebo paths for the services.
  // Flutter's bundled libraries must not override the simulator's libraries.
  Map<String, String> _cleanRosEnvironment() {
    final env = Map<String, String>.from(Platform.environment);
    for (final key in const [
      'LD_LIBRARY_PATH', 'LD_PRELOAD', 'PYTHONPATH', 'PYTHONHOME',
      'VIRTUAL_ENV', 'VIRTUAL_ENV_PROMPT', 'QT_PLUGIN_PATH',
      'QT_QPA_PLATFORM_PLUGIN_PATH', 'AMENT_PREFIX_PATH',
      'COLCON_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'GZ_RENDERING_ENGINE',
    ]) {
      env.remove(key);
    }
    env['PYTHONUNBUFFERED'] = '1';
    return env;
  }

  Future<bool> _waitForRosbridge() async {
    final deadline = DateTime.now().add(const Duration(seconds: 30));
    while (DateTime.now().isBefore(deadline)) {
      if (await _portIsOpen()) return true;
      if (_states['rosbridge']!.startsWith('Exited') ||
          _states['rosbridge'] == 'Error') {
        return false;
      }
      await Future<void>.delayed(const Duration(milliseconds: 500));
    }
    return false;
  }

  Future<String?> _queryRos(List<String> args) async {
    try {
      final result = await Process.run(
        '/bin/bash',
        ['--noprofile', '--norc', '-c', r'source "$1/env.sh" && shift && ros2 "$@"',
         'sentinel-ros', _repoPath, ...args],
        environment: _cleanRosEnvironment(),
        includeParentEnvironment: false,
      ).timeout(const Duration(seconds: 12));
      return result.exitCode == 0 ? result.stdout.toString().trim() : null;
    } catch (_) {
      return null;
    }
  }

  Future<Set<String>> _visibleNodes() async {
    final output = await _queryRos(['node', 'list', '--no-daemon', '--spin-time', '1']);
    return output?.split('\n').map((name) => name.trim()).toSet() ?? {};
  }

  Future<bool> _portIsOpen() async {
    try {
      final socket = await Socket.connect('127.0.0.1', 9090,
          timeout: const Duration(milliseconds: 800));
      socket.destroy();
      return true;
    } catch (_) {
      return false;
    }
  }

  Future<bool> _hasWorkspaceBridge(Set<String> nodes) async {
    for (final name in nodes.where((name) => name.endsWith('/rosbridge_websocket'))) {
      final port = await _queryRos([
        'param', 'get', name, 'port', '--hide-type', '--no-daemon',
        '--spin-time', '1', '--timeout', '2', '--service-timeout', '3',
      ]);
      if (port == '9090') return true;
    }
    return false;
  }

  void _reportBridgeConflict() {
    if (!mounted) return;
    final channel = _channel;
    final subscription = _wsSubscription;
    _channel = null;
    _wsSubscription = null;
    if (subscription != null) unawaited(subscription.cancel());
    if (channel != null) unawaited(_closeWebSocket(channel));
    _log('rosbridge', 'Port 9090 is in use, but no bridge on that port is visible in the '
        'workspace ROS domain. Stop the old bridge and start again.');
    setState(() {
      _states['rosbridge'] = 'Error';
      _connection = 'Port in use';
      _selectedLog = 'rosbridge';
      _clearNavigationSnapshot();
    });
    _selectPage(1);
  }

  String _shellCommand(String key) {
    switch (key) {
      case 'simulation':
        return r'source "$1/env.sh" && exec ros2 launch surveillance_sim sim_launch.py';
      case 'rosbridge':
        return r'source "$1/env.sh" && exec ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=127.0.0.1';
      default:
        throw ArgumentError('Unknown process: $key');
    }
  }

  Future<void> _startAll() async {
    if (_startingAll || _stoppingAll || _resettingSimulation) return;
    final generation = ++_launchGeneration;
    setState(() => _startingAll = true);
    try {
      if (!await File('$_repoPath/env.sh').exists()) {
        _log('simulation', 'Repository not found: $_repoPath/env.sh');
        _states['simulation'] = 'Error';
        if (mounted) _selectPage(1);
        unawaited(_connect());
        return;
      }
      // Clear old external markers before checking whether they still exist.
      for (final key in services.keys) {
        if (_states[key] == 'External' && !_processes.containsKey(key)) {
          _states[key] = 'Stopped';
        }
      }
      // Existing terminals must never be killed by the dashboard.
      final nodes = await _visibleNodes();
      if (!mounted || generation != _launchGeneration) return;
      final bridgeExternal = await _portIsOpen();
      if (!mounted || generation != _launchGeneration) return;
      if (!_processes.containsKey('rosbridge') && bridgeExternal) {
        final matches = await _hasWorkspaceBridge(nodes);
        if (!mounted || generation != _launchGeneration) return;
        if (!matches) {
          _reportBridgeConflict();
          return;
        }
        _states['rosbridge'] = 'External';
        _log('rosbridge', 'Found rosbridge in the workspace ROS domain. Reusing it.');
      }
      if (!_processes.containsKey('simulation') &&
          nodes.any(const {'/robot_reset', '/mpc_path_follower', '/camera_bridge'}.contains)) {
        _states['simulation'] = 'External';
        _log('simulation', 'Simulation nodes already exist. Reusing your terminal session.');
      }
      // Start sequentially. Starting Gazebo, PyTorch and the bridges together
      // can put heavy pressure on an older laptop. Diagnose rosbridge first.
      if (_states['rosbridge'] != 'External' &&
          !_processes.containsKey('rosbridge')) {
        await _startService('rosbridge');
      }
      if (!await _waitForRosbridge()) {
        _log('rosbridge', 'FAILED: port 9090 did not open. Open ROSBridge logs '
            'in the Launcher to see the underlying Python exception.');
        _states['rosbridge'] = 'Error';
        if (mounted) setState(() => _selectedLog = 'rosbridge');
        return;
      }
      if (!mounted || _stoppingAll || generation != _launchGeneration) return;
      unawaited(_connect());

      if (_states['simulation'] != 'External' &&
          !_processes.containsKey('simulation')) {
        await _startService('simulation');
      }
    } finally {
      if (mounted) setState(() => _startingAll = false);
    }
  }

  Future<void> _startService(String key) async {
    if (_processes.containsKey(key)) return;
    if (_states[key] == 'External') {
      _log(key, 'Managed externally. Stop it in its terminal first.');
      if (mounted) setState(() {});
      return;
    }
    if (key == 'simulation' && !await File('$_repoPath/env.sh').exists()) {
      _states[key] = 'Error';
      _log(key, 'Cannot find $_repoPath/env.sh');
      if (mounted) setState(() {});
      return;
    }
    _states[key] = 'Starting';
    if (key == 'simulation') _awaitingManualGoal = false;
    _log(key, 'Starting ${services[key]} ...');
    if (mounted) setState(() {});
    try {
      // Linux setsid creates a dedicated process group for every service.
      // This lets Stop send SIGINT to the whole group rather than using pkill -f.
      final process = await Process.start(
        'setsid',
        ['/bin/bash', '--noprofile', '--norc', '-c', _shellCommand(key), 'sentinel-ros', _repoPath],
        workingDirectory: key == 'simulation' ? _repoPath : _home,
        environment: _cleanRosEnvironment(),
        includeParentEnvironment: false,
        mode: ProcessStartMode.normal,
      );
      _processes[key] = process;
      _states[key] = 'Running';
      _log(key, 'Started (PID ${process.pid}).');
      _logSubscriptions.add(process.stdout
          .transform(const Utf8Decoder(allowMalformed: true))
          .transform(const LineSplitter())
          .listen((line) => _log(key, line)));
      _logSubscriptions.add(process.stderr
          .transform(const Utf8Decoder(allowMalformed: true))
          .transform(const LineSplitter())
          .listen((line) => _log(key, line)));
      unawaited(process.exitCode.then((code) {
        if (identical(_processes[key], process)) {
          _processes.remove(key);
          _states[key] = code == 0 ? 'Stopped' : 'Exited ($code)';
          _log(key, 'Process exited with code $code.');
          if (mounted) setState(() {});
        }
      }));
    } catch (e) {
      _states[key] = 'Error';
      _log(key, 'Cannot start: $e');
    }
    if (mounted) setState(() {});
  }

  Future<void> _stopService(String key) async {
    final proc = _processes[key];
    if (proc == null) {
      if (_states[key] == 'External') {
        _log(key, 'Started outside the dashboard; stop that terminal manually.');
      }
      if (mounted) setState(() {});
      return;
    }
    _states[key] = 'Stopping';
    _log(key, 'Sending Ctrl+C (SIGINT) to process group ${proc.pid} ...');
    if (mounted) setState(() {});
    try {
      proc.kill(ProcessSignal.sigint);
      await proc.exitCode.timeout(const Duration(seconds: 12));
    } on TimeoutException {
      _log(key, 'Shutdown timed out; sending SIGTERM to the owned process group.');
    } catch (e) {
      _log(key, 'Stop warning: $e');
    }
    final group = '-${proc.pid}';
    try {
      final terminated = await Process.run('/bin/kill', ['-TERM', '--', group]);
      if (terminated.exitCode == 0) {
        await Future<void>.delayed(const Duration(seconds: 2));
        await Process.run('/bin/kill', ['-KILL', '--', group]);
      }
    } catch (e) {
      _log(key, 'Process group cleanup warning: $e');
    }
    if (mounted) setState(() {});
  }

  Future<void> _stopAll() async {
    if (_stoppingAll) return;
    _launchGeneration++;
    if (mounted) setState(() {
      _stoppingAll = true;
      _resetSpeedControl();
    });
    try {
      for (final key in ['simulation', 'rosbridge']) {
        await _stopService(key);
      }
    } finally {
      if (mounted) setState(() => _stoppingAll = false);
    }
  }

  void _requestActivitySubscription({bool force = false}) {
    if (_connection != 'Connected' || _channel == null) return;
    final now = DateTime.now();
    if (!force && _lastActivitySubscribe != null &&
        now.difference(_lastActivitySubscribe!) < const Duration(seconds: 15)) {
      return;
    }
    _lastActivitySubscribe = now;
    for (final topic in topics) {
      if (_onDemandCameraTopics.contains(topic) && topic != _onDemandCameraTopic) continue;
      final retained = retainedTopics.contains(topic);
      if (!force && (_active(topic) || (retained && _lastSeen.containsKey(topic)))) {
        continue;
      }
      if (!force) _unsubscribeTopic(topic);
      _subscribeTopic(topic);
    }
  }

  void _subscribeTopic(String topic) {
    final compressed = topic.endsWith('/compressed');
    _channel?.sink.add(jsonEncode({
      'op': 'subscribe', 'id': 'sentinel-$topic', 'topic': topic, 'type': topicTypes[topic],
      'throttle_rate': compressed ? 250 : 400,
      'queue_length': 1,
      if (retainedTopics.contains(topic)) 'qos': {
        'depth': 1, 'reliability': 'reliable', 'durability': 'transient_local',
      } else if (compressed) 'qos': {
        'depth': 1, 'reliability': 'best_effort', 'durability': 'volatile',
      },
    }));
  }

  void _unsubscribeTopic(String topic) {
    _channel?.sink.add(jsonEncode({'op': 'unsubscribe', 'id': 'sentinel-$topic', 'topic': topic}));
  }

  void _selectPage(int page) {
    if (_page == page) return;
    final previousTopic = _onDemandCameraTopic;
    setState(() => _page = page);
    _updateCameraSubscription(previousTopic);
  }

  void _selectCamera(_CameraView camera) {
    if (_cameraView == camera) return;
    final previousTopic = _onDemandCameraTopic;
    setState(() => _cameraView = camera);
    _updateCameraSubscription(previousTopic);
  }

  void _updateCameraSubscription(String? previousTopic) {
    final topic = _onDemandCameraTopic;
    if (previousTopic == topic) return;
    _onDemandCameraFrame = null;
    if (previousTopic != null) _lastSeen.remove(previousTopic);
    if (_connection != 'Connected') return;
    if (previousTopic != null) _unsubscribeTopic(previousTopic);
    if (topic != null) _subscribeTopic(topic);
  }

  Future<void> _closeWebSocket(WebSocketChannel channel) async {
    try {
      await channel.sink.close();
    } catch (_) {
      // An already-disconnected socket may fail to send a close frame.
    }
  }

  void _clearNavigationSnapshot() {
    _map = null;
    _amcl = null;
    _planned = null;
    _smoothed = null;
    _navigationGoal = null;
    _mapSelection = _MapSelection.none;
    _lastSeen.clear();
    _mapRequestId = null;
  }

  Future<void> _connect() async {
    if (_connecting || !mounted) return;
    _connecting = true;
    _lastConnectionTry = DateTime.now();
    WebSocketChannel? candidate;
    try {
      final previous = _channel;
      _channel = null;
      await _wsSubscription?.cancel();
      _wsSubscription = null;
      if (previous != null) unawaited(_closeWebSocket(previous));
      if (!mounted) return;
      setState(() {
        _connection = 'Connecting';
        _clearNavigationSnapshot();
        _resetTimeout?.cancel();
        _resetRequestId = null;
        _measuredSpeed = null;
        _navigationState = null;
        _cycleState = null;
        _trackCameras = null;
        _onDemandCameraFrame = null;
        _resetSpeedControl();
      });
      if (!_processes.containsKey('rosbridge') &&
          await File('$_repoPath/env.sh').exists() && await _portIsOpen() &&
          !await _hasWorkspaceBridge(await _visibleNodes())) {
        _reportBridgeConflict();
        return;
      }
      if (!mounted) return;
      final channel = widget.connect(Uri.parse('ws://127.0.0.1:9090'));
      candidate = channel;
      await channel.ready.timeout(const Duration(seconds: 4));
      if (!mounted) {
        unawaited(_closeWebSocket(channel));
        return;
      }
      _channel = channel;
      candidate = null;
      channel.sink.add(jsonEncode({
        'op': 'advertise',
        'topic': '/manual_goal_pose',
        'type': topicTypes['/manual_goal_pose'],
      }));
      channel.sink.add(jsonEncode({
        'op': 'advertise',
        'topic': _personCommandTopic,
        'type': 'geometry_msgs/msg/PoseStamped',
      }));
      _wsSubscription = channel.stream.listen(
        _onMessage,
        onError: (Object error) {
          _log('rosbridge', 'WebSocket disconnected: $error');
          if (mounted) setState(() {
            _connection = 'Disconnected';
            _mapSelection = _MapSelection.none;
            _resetSpeedControl();
          });
        },
        onDone: () {
          if (mounted) setState(() {
            _connection = 'Disconnected';
            _mapSelection = _MapSelection.none;
            _resetSpeedControl();
          });
        },
      );
      if (mounted) setState(() => _connection = 'Connected');
      _lastActivitySubscribe = null;
      _requestActivitySubscription(force: true);
    } catch (error) {
      // A failed handshake can leave the close future pending indefinitely.
      if (candidate != null) unawaited(_closeWebSocket(candidate));
      _log('rosbridge', 'WebSocket connection failed: $error');
      if (mounted) setState(() => _connection = 'Disconnected');
    } finally {
      _connecting = false;
    }
  }

  void _onMessage(dynamic data) {
    if (data is! String) return;
    try {
      final event = jsonDecode(data);
      if (event is! Map) return;
      if (event['op'] == 'service_response' && _resetRequestId != null &&
          event['id'] == _resetRequestId) {
        final values = event['values'];
        final success = event['result'] == true && values is Map && values['success'] == true;
        final message = values is Map ? values['message'] : values;
        _finishRobotReset(success, message is String && message.isNotEmpty
            ? message : 'Could not reset the robot. Check the Simulation log.');
        return;
      }
      if (event['op'] == 'service_response' && _mapRequestId != null &&
          event['id'] == _mapRequestId) {
        _mapRequestId = null;
        final values = event['values'];
        if (event['result'] == true && values is Map) _acceptMap(values['map']);
        return;
      }
      if (event['op'] == 'service_response' && _speedRequestId != null &&
          event['id'] == _speedRequestId) {
        _handleSpeedResponse(event);
        return;
      }
      if (event['op'] == 'status') {
        _log('rosbridge', 'Server ${event['level'] ?? 'info'}: ${event['msg'] ?? event}');
        return;
      }
      if (event['op'] != 'publish') return;
      final topic = event['topic'];
      final message = event['msg'];
      if (topic is! String || message is! Map) return;
      if (_onDemandCameraTopics.contains(topic) && topic != _onDemandCameraTopic) return;
      if (topic == '/map') {
        _acceptMap(message);
        return;
      }
      final msg = Map<String, dynamic>.from(message);
      Uint8List? bytes;
      if (topic.endsWith('/compressed')) {
        final encoded = msg['data'];
        if (encoded is! String || encoded.isEmpty) return;
        bytes = base64Decode(encoded);
      }
      if (!mounted) return;
      setState(() {
        _lastSeen[topic] = DateTime.now();
        switch (topic) {
          case surveillanceCameraTopic:
            _camera = bytes;
            break;
          case robotCameraTopic:
          case southwestCameraTopic:
          case southeastCameraTopic:
            _onDemandCameraFrame = bytes;
            break;
          case '/yolo/annotated/compressed':
            _annotated = bytes;
            break;
          case '/person_activity':
            _activity.insert(0, ActivityEntry(DateTime.now(), '${msg['data'] ?? 'Unknown'}'));
            if (_activity.length > 300) _activity.removeLast();
            break;
          case '/person_map':
            _personOnMap = _mapCoordinates(msg, msg['point']);
            break;
          case _trackCameraTopic:
            final sources = msg['data'];
            _trackCameras = sources is String && sources.isNotEmpty
                ? sources.split(', ').map((name) => _trackCameraLabels[name] ?? name).join(', ')
                : null;
            break;
          case _actorMapTopic:
            _actorOnMap = _mapCoordinates(msg, msg['point']);
            break;
          case _personStatusTopic:
            final status = msg['data'];
            _personStatus = status is String ? status : null;
            break;
          case '/goal_pose':
          case '/manual_goal_pose':
          case _personApproachTopic:
            if (topic == '/goal_pose' && _awaitingManualGoal) break;
            if (topic == _personApproachTopic) _awaitingManualGoal = false;
            final pose = msg['pose'];
            _navigationGoal = _mapCoordinates(msg, pose is Map ? pose['position'] : null);
            break;
          case '/amcl_pose':
            _amcl = msg;
            break;
          case '/odom':
            final velocity = msg['twist'];
            final twist = velocity is Map ? velocity['twist'] : null;
            final linear = twist is Map ? twist['linear'] : null;
            final speed = linear is Map ? linear['x'] : null;
            _measuredSpeed = speed is num && speed.isFinite ? speed.abs().toDouble() : null;
            break;
          case '$robotController/state':
            final state = msg['data'];
            _navigationState = state is String ? state : null;
            break;
          case '/surveillance_cycle/state':
            final phase = msg['data'];
            _cycleState = phase is String ? phase : null;
            break;
          case '/planned_path':
            _planned = msg;
            break;
          case '/smoothed_path':
            _smoothed = msg;
            break;
        }
      });
    } catch (_) {
      // A badly encoded message should not crash the whole monitoring app.
    }
  }

  void _requestMap() {
    if (!mounted || _map != null || _connection != 'Connected' || _stoppingAll) return;
    final channel = _channel;
    if (channel == null) return;
    final id = 'map-snapshot-${++_mapRequestCount}';
    _mapRequestId = id;
    channel.sink.add(jsonEncode({
      'op': 'call_service',
      'id': id,
      'service': '/map_server/map',
      'args': <String, dynamic>{},
      'timeout': 4.0,
    }));
  }

  void _acceptMap(Object? message) {
    if (!mounted || message is! Map) return;
    final info = message['info'];
    final cells = message['data'];
    if (info is! Map || cells is! List) return;
    final width = info['width'];
    final height = info['height'];
    final resolution = info['resolution'];
    if (width is! int || height is! int || width <= 0 || height <= 0 ||
        resolution is! num || !resolution.isFinite || resolution <= 0 ||
        cells.length != width * height) return;
    setState(() {
      _map = Map<String, dynamic>.from(message);
      _lastSeen['/map'] = DateTime.now();
      _mapRequestId = null;
    });
  }

  bool _active(String topic) {
    final last = _lastSeen[topic];
    return last != null && DateTime.now().difference(last).inSeconds < 5;
  }

  Future<void> _editRepoPath(BuildContext dialogContext) async {
    var draft = _repoPath;
    final next = await showDialog<String>(
      context: dialogContext,
      builder: (context) => AlertDialog(
        title: const Text('ROS workspace path'),
        content: TextFormField(
          initialValue: _repoPath,
          onChanged: (value) => draft = value,
          decoration: const InputDecoration(labelText: 'Folder containing env.sh'),
        ),
        actions: [
          TextButton(onPressed: () => Navigator.pop(context), child: const Text('Cancel')),
          FilledButton(onPressed: () => Navigator.pop(context, draft.trim()), child: const Text('Save')),
        ],
      ),
    );
    if (next == null || next.isEmpty || !mounted) return;
    setState(() => _repoPath = next);
  }

  @override
  void dispose() {
    WidgetsBinding.instance.removeObserver(this);
    _ticker?.cancel();
    _mapRetry?.cancel();
    _resetTimeout?.cancel();
    _speedReplyTimeout?.cancel();
    _speedInput.dispose();
    _wsSubscription?.cancel();
    _channel?.sink.close();
    for (final sub in _logSubscriptions) {
      sub.cancel();
    }
    // Best effort if the app is force-closed: use Stop All for a clean exit.
    for (final proc in _processes.values) {
      Process.run('/bin/kill', ['-INT', '--', '-${proc.pid}']);
    }
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      title: 'Sentinel • Surveillance Control',
      scaffoldMessengerKey: _messengerKey,
      debugShowCheckedModeBanner: false,
      theme: ThemeData(
        useMaterial3: true,
        brightness: Brightness.light,
        scaffoldBackgroundColor: bg,
        colorScheme: const ColorScheme.light(primary: mint, secondary: sky, surface: panel, onSurface: ink),
        cardTheme: CardThemeData(color: panel, elevation: 0),
        textTheme: const TextTheme(
          headlineMedium: TextStyle(color: ink, fontSize: 28, fontWeight: FontWeight.w800),
          titleLarge: TextStyle(color: ink, fontSize: 18, fontWeight: FontWeight.w700),
          bodyMedium: TextStyle(color: ink),
        ),
      ),
      home: Scaffold(
        body: LayoutBuilder(builder: (context, size) {
          final wide = size.maxWidth >= 950;
          return Row(children: [
            if (wide) _sidebar(),
            Expanded(child: Column(children: [
              _header(),
              if (!wide)
                SizedBox(height: 62, child: ListView.builder(
                  scrollDirection: Axis.horizontal,
                  itemCount: pages.length,
                  itemBuilder: (context, index) => Padding(
                    padding: const EdgeInsets.symmetric(horizontal: 3, vertical: 5),
                    child: ChoiceChip(
                      label: Text(pages[index].$1),
                      selected: _page == index,
                      onSelected: (_) => _selectPage(index),
                    ),
                  ),
                )),
              Expanded(child: Padding(
                padding: const EdgeInsets.all(22),
                child: _content(),
              )),
            ])),
          ]);
        }),
      ),
    );
  }

  Widget _sidebar() => Container(
    width: 244,
    padding: const EdgeInsets.fromLTRB(16, 27, 16, 16),
    decoration: const BoxDecoration(
      color: panel,
      border: Border(right: BorderSide(color: edge)),
    ),
    child: ListView(children: [
      Row(children: [
        Container(
          padding: const EdgeInsets.all(10),
          decoration: BoxDecoration(color: mint.withValues(alpha: .13), borderRadius: BorderRadius.circular(12)),
          child: const Icon(Icons.radar_rounded, color: mint, size: 28),
        ),
        const SizedBox(width: 10),
        const Expanded(child: Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
          Text('SENTINEL', style: TextStyle(color: ink, fontSize: 19, fontWeight: FontWeight.w900, letterSpacing: 2)),
          Text('OPERATIONS', style: TextStyle(color: muted, fontSize: 10, letterSpacing: 2)),
        ])),
      ]),
      const SizedBox(height: 43),
      const Padding(
        padding: EdgeInsets.only(left: 13, bottom: 12),
        child: Text('CONTROL ROOM', style: TextStyle(color: muted, fontSize: 11, letterSpacing: 2)),
      ),
      for (var i = 0; i < pages.length; i++)
        Padding(
          padding: const EdgeInsets.only(bottom: 5),
          child: Material(
            color: _page == i ? mint.withValues(alpha: .12) : Colors.transparent,
            borderRadius: BorderRadius.circular(11),
            child: ListTile(
              dense: true,
              shape: RoundedRectangleBorder(borderRadius: BorderRadius.circular(11)),
              leading: Icon(pages[i].$2, color: _page == i ? mint : muted, size: 21),
              title: Text(pages[i].$1, style: TextStyle(
                color: _page == i ? mint : ink,
                fontWeight: _page == i ? FontWeight.w700 : FontWeight.w500,
              )),
              onTap: () => _selectPage(i),
            ),
          ),
        ),
      const SizedBox(height: 24),
      _box(child: const Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
        Text('ROS 2 LYRICAL', style: TextStyle(color: mint, fontWeight: FontWeight.bold, letterSpacing: 1)),
        SizedBox(height: 5),
        Text('Gazebo Jetty  •  TurtleBot4', style: TextStyle(color: muted, fontSize: 11)),
        SizedBox(height: 5),
        Text('Linux desktop', style: TextStyle(color: muted, fontSize: 11)),
      ])),
    ]),
  );

  Widget _header() => Container(
    height: 88,
    padding: const EdgeInsets.symmetric(horizontal: 25),
    decoration: const BoxDecoration(border: Border(bottom: BorderSide(color: edge))),
    child: Row(children: [
      Expanded(child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        mainAxisAlignment: MainAxisAlignment.center,
        children: [
          Text(pages[_page].$1, style: const TextStyle(color: ink, fontSize: 24, fontWeight: FontWeight.w800)),
          const Text('Surveillance workspace',
              style: TextStyle(color: muted, fontSize: 12)),
        ],
      )),
      _badge(switch (_connection) {
          'Connected' => 'ROSBRIDGE ONLINE',
          'Port in use' => 'ROSBRIDGE PORT IN USE',
          _ => 'RECONNECTING',
        },
          _connection == 'Connected' ? mint : yellow),
      const SizedBox(width: 12),
      IconButton(tooltip: 'Reconnect WebSocket', onPressed: () => unawaited(_connect()),
          icon: const Icon(Icons.refresh_rounded)),
    ]),
  );

  Widget _content() {
    switch (_page) {
      case 0:
        return _overviewPage();
      case 1:
        return _launcherPage();
      case _cameraPageIndex:
        return _cameraPage();
      case 3:
        return _yoloLitePage();
      case 4:
        return _mapPage();
      case 5:
        return _activityPage();
      default:
        return _statusPage();
    }
  }

  Widget _box({required Widget child, EdgeInsets padding = const EdgeInsets.all(17)}) =>
      Container(
        padding: padding,
        decoration: BoxDecoration(
          color: panel,
          border: Border.all(color: edge),
          borderRadius: BorderRadius.circular(20),
        ),
        child: child,
      );

  Widget _badge(String text, Color color) => Container(
    padding: const EdgeInsets.symmetric(horizontal: 11, vertical: 8),
    decoration: BoxDecoration(color: color.withValues(alpha: .11), borderRadius: BorderRadius.circular(9)),
    child: Row(mainAxisSize: MainAxisSize.min, children: [
      Icon(Icons.circle, size: 8, color: color),
      const SizedBox(width: 7),
      Flexible(child: Text(text, style: TextStyle(color: color, fontSize: 11, fontWeight: FontWeight.w800, letterSpacing: .6))),
    ]),
  );

  Widget _sectionTitle(String title, String caption) => Padding(
    padding: const EdgeInsets.only(bottom: 16),
    child: Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
      Text(title, style: const TextStyle(color: ink, fontSize: 20, fontWeight: FontWeight.w800)),
      const SizedBox(height: 3),
      Text(caption, style: const TextStyle(color: muted, fontSize: 12)),
    ]),
  );

  Widget _metric(String title, String value, IconData icon, Color color, String hint) =>
      _box(child: Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
        Row(children: [
          Icon(icon, color: color, size: 21),
          const Spacer(),
          Icon(Icons.north_east, color: color.withValues(alpha: .55), size: 17),
        ]),
        const SizedBox(height: 17),
        Text(value, style: const TextStyle(color: ink, fontSize: 27, fontWeight: FontWeight.w900)),
        const SizedBox(height: 5),
        Text(title, style: const TextStyle(color: ink, fontWeight: FontWeight.w600)),
        const SizedBox(height: 4),
        Text(hint, style: const TextStyle(color: muted, fontSize: 11)),
      ]));

  Widget _overviewPage() {
    final counts = <String, int>{};
    for (final item in _activity) {
      counts[item.label] = (counts[item.label] ?? 0) + 1;
    }
    final active = topics.where(_active).length;
    return SingleChildScrollView(child: Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        _sectionTitle('Mission overview', 'Live summary of your Gazebo surveillance environment'),
        LayoutBuilder(builder: (context, constraints) {
          final narrow = constraints.maxWidth < 710;
          final cards = [
            _metric('Recent streams', '$active / ${topics.length}', Icons.wifi_tethering_rounded, mint, 'Messages received in the last 5 seconds'),
            _metric('Activity events', '${_activity.length}', Icons.directions_walk_rounded, sky, 'This dashboard session'),
            _metric('Staying alerts', '${counts['Staying'] ?? 0}', Icons.warning_amber_rounded, yellow, 'Classified as Staying'),
          ];
          if (narrow) {
            return Column(children: [for (final card in cards) Padding(
              padding: const EdgeInsets.only(bottom: 12), child: SizedBox(width: double.infinity, child: card))]);
          }
          return Row(children: [for (var i = 0; i < cards.length; i++) ...[
            Expanded(child: cards[i]), if (i < cards.length - 1) const SizedBox(width: 14),
          ]]);
        }),
        const SizedBox(height: 22),
        _sectionTitle('Live surveillance', 'Camera and person detection'),
        SizedBox(height: 280, width: double.infinity, child: _box(
          padding: const EdgeInsets.all(8),
          child: ClipRRect(borderRadius: BorderRadius.circular(14),
            child: _annotated != null || _camera != null
                ? Image.memory(_annotated ?? _camera!, gaplessPlayback: true, fit: BoxFit.contain)
                : const Center(child: Text('Waiting for camera frames'))),
        )),
        const SizedBox(height: 22),
        _box(child: Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
          Row(children: [
            const Icon(Icons.play_circle_outline_rounded, color: mint),
            const SizedBox(width: 10),
            const Expanded(child: Text('Automatic ROS startup', style: TextStyle(color: ink, fontWeight: FontWeight.w800, fontSize: 17))),
            _badge(_states.values.every((v) => v == 'Running' || v == 'External') ? 'SERVICES READY' : 'CHECK LAUNCHER',
                _states.values.every((v) => v == 'Running' || v == 'External') ? mint : yellow),
          ]),
          const SizedBox(height: 13),
          const Text('The app starts rosbridge and the simulation. The simulation provides the camera feed.',
              style: TextStyle(color: muted)),
          const SizedBox(height: 15),
          Wrap(spacing: 10, runSpacing: 10, children: [
            FilledButton.icon(onPressed: _startingAll ? null : () => unawaited(_startAll()),
                icon: const Icon(Icons.play_arrow_rounded), label: const Text('Start missing services')),
            OutlinedButton.icon(onPressed: () => _selectPage(1),
                icon: const Icon(Icons.terminal_rounded), label: const Text('Open launcher')),
          ]),
        ])),
        const SizedBox(height: 22),
        _sectionTitle('Latest activity', 'YOLO classifications received from /person_activity'),
        _activity.isEmpty
            ? _box(child: const Text('Waiting for the first person activity message...'))
            : _box(child: Column(children: [
                for (final item in _activity.take(8)) _activityRow(item),
              ])),
      ],
    ));
  }

  Widget _launcherPage() => SingleChildScrollView(
        padding: EdgeInsets.zero,
        child: Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
    _sectionTitle('Process launcher', 'Manage only the processes this dashboard starts. External terminal sessions are protected.'),
    _box(child: Column(children: [
      Row(children: [
        const Expanded(child: Text('ROS workspace', style: TextStyle(color: ink, fontWeight: FontWeight.w700))),
        Flexible(child: Text(_repoPath, overflow: TextOverflow.ellipsis, style: const TextStyle(color: muted, fontSize: 12))),
        Builder(builder: (context) => IconButton(onPressed: () => unawaited(_editRepoPath(context)),
            tooltip: 'Change ROS repository path', icon: const Icon(Icons.edit_outlined, size: 20))),
      ]),
      const Divider(color: edge),
      Row(children: [
        const Expanded(child: Text('Auto-start when dashboard opens', style: TextStyle(color: ink))),
        Switch(value: _autoStart, onChanged: (value) => setState(() => _autoStart = value)),
      ]),
      const Text('The switch applies to this session; auto-start is enabled by default on each new launch.',
          style: TextStyle(color: muted, fontSize: 11)),
    ])),
    const SizedBox(height: 14),
    Wrap(spacing: 10, runSpacing: 10, children: [
      FilledButton.icon(
        onPressed: _startingAll || _stoppingAll || _resettingSimulation ? null : () => unawaited(_startAll()),
        icon: const Icon(Icons.play_arrow_rounded),
        label: Text(_startingAll ? 'Starting...' : 'Start all / detect existing'),
      ),
      OutlinedButton.icon(
        onPressed: _startingAll || _stoppingAll || _resettingSimulation ? null : () => unawaited(_stopAll()),
        icon: const Icon(Icons.stop_circle_outlined), label: const Text('Stop my processes'),
      ),
    ]),
    const SizedBox(height: 15),
    for (final key in services.keys) Padding(
      padding: const EdgeInsets.only(bottom: 8),
      child: _box(padding: const EdgeInsets.symmetric(horizontal: 14, vertical: 10), child: Row(children: [
        Icon(key == 'simulation' ? Icons.smart_toy_rounded
            : key == 'rosbridge' ? Icons.hub_rounded : Icons.photo_camera_rounded,
            color: _states[key] == 'Running' || _states[key] == 'External' ? mint : muted),
        const SizedBox(width: 12),
        Expanded(child: Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
          Text(services[key]!, style: const TextStyle(color: ink, fontWeight: FontWeight.w600)),
          const SizedBox(height: 4),
          Text(_states[key] == 'External' ? 'Started in an external terminal' : 'Process: $key',
              style: const TextStyle(color: muted, fontSize: 11)),
        ])),
        _badge(_states[key]!, _states[key] == 'Running' || _states[key] == 'External'
            ? mint : _states[key] == 'Error' ? red : yellow),
        const SizedBox(width: 10),
        IconButton(tooltip: 'Start', onPressed: _resettingSimulation || _states[key] == 'External' ||
              _processes.containsKey(key) ? null : () => unawaited(_startService(key)),
            icon: const Icon(Icons.play_arrow_rounded, color: mint)),
        IconButton(tooltip: 'Stop owned process', onPressed: !_resettingSimulation && _processes.containsKey(key)
            ? () => unawaited(_stopService(key)) : null,
            icon: const Icon(Icons.stop_rounded, color: red)),
        IconButton(tooltip: 'View logs', onPressed: () => setState(() => _selectedLog = key),
            icon: const Icon(Icons.list_alt_rounded)),
      ])),
    ),
    const SizedBox(height: 3),
    Row(children: [
      const Text('CONSOLE OUTPUT', style: TextStyle(color: muted, letterSpacing: 1.4, fontWeight: FontWeight.w700, fontSize: 11)),
      const SizedBox(width: 12),
      Expanded(child: DropdownButton<String>(
        value: _selectedLog,
        isExpanded: true,
        underline: const SizedBox.shrink(),
        items: [for (final key in services.keys)
          DropdownMenuItem(value: key, child: Text(services[key]!, overflow: TextOverflow.ellipsis))],
        onChanged: (value) { if (value != null) setState(() => _selectedLog = value); },
      )),
    ]),
    const SizedBox(height: 5),
    SizedBox(height: 240, child: _box(padding: const EdgeInsets.all(12), child: ListView.builder(
      reverse: true,
      itemCount: _logs[_selectedLog]!.length,
      itemBuilder: (context, i) {
        final line = _logs[_selectedLog]![_logs[_selectedLog]!.length - i - 1];
        final color = line.contains('ERROR') || line.contains('Traceback') ? red
            : line.contains('WARN') ? yellow : ink;
        return Padding(padding: const EdgeInsets.only(bottom: 5),
          child: SelectableText(line, style: TextStyle(
            fontFamily: 'monospace', fontSize: 11.5, color: color, height: 1.45)));
      },
    ))),
  ]));

  Widget _cameraPage() {
    final view = _cameraView;
    final topic = view.topic;
    final bytes = view == _CameraView.overhead ? _camera : _onDemandCameraFrame;
    final live = _connection == 'Connected' && bytes != null && _active(topic);
    final status = live ? 'LIVE FEED' : (bytes == null ? 'AWAITING SIGNAL' : 'LAST FRAME');
    final placeholder = view == _CameraView.robot
        ? 'Waiting for the TurtleBot camera. The feed starts after the robot spawns.'
        : 'Waiting for frames from this camera. Check the Simulation log.';

    return Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
        _sectionTitle('Camera feeds', view.description),
        Wrap(spacing: 8, runSpacing: 8, children: [
          for (final camera in _CameraView.values)
            ChoiceChip(
              label: Text(camera.label),
              selected: view == camera,
              onSelected: (_) => _selectCamera(camera),
            ),
        ]),
        const SizedBox(height: 10),
        Wrap(spacing: 12, runSpacing: 6, crossAxisAlignment: WrapCrossAlignment.center, children: [
          _badge(status, live ? mint : yellow),
          Text(topic, style: const TextStyle(color: muted, fontSize: 12)),
        ]),
        const SizedBox(height: 16),
        Expanded(child: _box(child: SizedBox.expand(child: bytes == null
            ? Center(child: Column(mainAxisSize: MainAxisSize.min, children: [
                const Icon(Icons.videocam_off_outlined, color: muted, size: 52),
                const SizedBox(height: 15),
                SizedBox(width: 450, child: Text(placeholder,
                    textAlign: TextAlign.center, style: const TextStyle(color: muted))),
              ]))
            : ClipRRect(borderRadius: BorderRadius.circular(10), child: InteractiveViewer(
                key: ValueKey(topic),
                minScale: .6, maxScale: 5,
                child: Image.memory(bytes, gaplessPlayback: true,
                    fit: BoxFit.contain, width: double.infinity, height: double.infinity),
              ))))),
      ]);
  }

  Widget _yoloLitePage() {
    final cameraLive = _active(surveillanceCameraTopic) && _camera != null;
    final annotatedLive = _active('/yolo/annotated/compressed') && _annotated != null;
    final displayedFrame = annotatedLive ? _annotated : _camera ?? _annotated;
    final activityLive = _active('/person_activity') && _activity.isNotEmpty;
    final label = activityLive ? _activity.first.label.trim() : 'Waiting';
    final detectionStatus = annotatedLive ? 'NO RECENT DETECTION' : 'WAITING FOR YOLO';
    final track = _connection == 'Connected' && _active('/person_map') ? _personOnMap : null;
    final trackCameras = _active(_trackCameraTopic) ? _trackCameras : null;
    final activityKey = label.toLowerCase();
    final isStaying = activityKey == 'staying';
    final isRunning = activityKey == 'running';
    final activityColor = isStaying ? yellow : (isRunning ? red : sky);
    final activityIcon = isStaying ? Icons.person_pin_circle_outlined
        : (isRunning ? Icons.directions_run : Icons.directions_walk);
    final lastGoal = _lastSeen['/goal_pose'];
    final goalRecentlyPublished = lastGoal != null &&
        DateTime.now().difference(lastGoal).inSeconds < 40;
    final walks = _activity.where((e) => e.label.trim().toLowerCase() == 'walking').length;
    final stays = _activity.where((e) => e.label.trim().toLowerCase() == 'staying').length;
    final runs = _activity.where((e) => e.label.trim().toLowerCase() == 'running').length;

    final feed = _box(
      padding: const EdgeInsets.all(9),
      child: ClipRRect(
        borderRadius: BorderRadius.circular(10),
        child: ColoredBox(
          color: const Color(0xFF060C13),
          child: Stack(fit: StackFit.expand, children: [
            if (displayedFrame == null)
              const Center(child: Column(mainAxisSize: MainAxisSize.min, children: [
                Icon(Icons.videocam_off_outlined, color: muted, size: 46),
                SizedBox(height: 12),
                Text('Waiting for the surveillance camera...',
                    style: TextStyle(color: muted)),
              ]))
            else
              Image.memory(displayedFrame, gaplessPlayback: true, fit: BoxFit.contain),
            Positioned(top: 13, left: 13,
                child: _badge(annotatedLive || cameraLive ? 'LIVE CAMERA' : 'CAMERA NOT LIVE',
                    annotatedLive || cameraLive ? mint : yellow)),
            Positioned(bottom: 13, left: 13, right: 13,
              child: Align(alignment: Alignment.bottomLeft,
                child: Container(
                  padding: const EdgeInsets.symmetric(horizontal: 14, vertical: 10),
                  decoration: BoxDecoration(
                    color: const Color(0xEEFFFFFF),
                    border: Border.all(color: edge),
                    borderRadius: BorderRadius.circular(11),
                  ),
                  child: Row(mainAxisSize: MainAxisSize.min, children: [
                    Icon(activityLive ? activityIcon : Icons.hourglass_empty,
                        size: 19, color: activityLive ? activityColor : muted),
                    const SizedBox(width: 9),
                    Text(activityLive ? label.toUpperCase() : detectionStatus,
                        style: TextStyle(color: activityLive ? activityColor : muted,
                            fontWeight: FontWeight.bold, letterSpacing: 0.7)),
                  ]),
                ),
              ),
            ),
          ]),
        ),
      ),
    );

    final details = _box(child: ListView(children: [
      const Text('CURRENT ACTIVITY', style: TextStyle(
          color: muted, fontSize: 11, letterSpacing: 1.3,
          fontWeight: FontWeight.bold)),
      const SizedBox(height: 10),
      Row(children: [
        Icon(activityIcon, color: activityLive ? activityColor : muted, size: 26),
        const SizedBox(width: 11),
        Expanded(child: Text(activityLive ? label : 'No recent activity',
            style: const TextStyle(color: ink, fontSize: 22, fontWeight: FontWeight.w800))),
      ]),
      const SizedBox(height: 12),
      if (goalRecentlyPublished)
        _badge('NAVIGATION GOAL PUBLISHED', red)
      else if (activityLive && isStaying)
        _badge('STAYING DETECTED', yellow)
      else
        _badge(activityLive ? 'ACTIVITY MONITORING' : detectionStatus,
            activityLive ? mint : yellow),
      const SizedBox(height: 9),
      Text(
        track == null ? 'Waiting for a calibrated person detection.' : 'Kalman track ${_meters(track)}',
        style: const TextStyle(color: muted, fontSize: 12, height: 1.5),
      ),
      if (track != null && trackCameras != null)
        Text('Contributing cameras · $trackCameras',
            style: const TextStyle(color: muted, fontSize: 12, height: 1.5)),
      const SizedBox(height: 15),
      const Divider(color: edge),
      const SizedBox(height: 13),
      const Text('SESSION COUNTS', style: TextStyle(
          color: muted, fontSize: 11, letterSpacing: 1.3,
          fontWeight: FontWeight.bold)),
      const SizedBox(height: 12),
      Wrap(spacing: 8, runSpacing: 8, children: [
        _badge('WALKING  $walks', sky),
        _badge('STAYING  $stays', yellow),
        _badge('RUNNING  $runs', red),
      ]),
      const SizedBox(height: 15),
      const Divider(color: edge),
      const SizedBox(height: 10),
      const Text('DETECTION FEED', style: TextStyle(
          color: mint, fontSize: 11, fontWeight: FontWeight.bold,
          letterSpacing: 1.2)),
      const SizedBox(height: 7),
      const Text(
        'YOLO shows a contributing camera when it sees the person. The map shows the filtered track.',
        style: TextStyle(color: muted, fontSize: 12, height: 1.5),
      ),
    ]));

    return Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
      _sectionTitle('YOLO activity monitor',
          'One person track from the surveillance and robot cameras'),
      Wrap(spacing: 9, runSpacing: 8, children: [
        _badge(cameraLive ? 'CAMERA LIVE' : 'NO CAMERA SIGNAL',
            cameraLive ? mint : yellow),
        _badge(activityLive ? 'ACTIVITY LIVE' : detectionStatus,
            activityLive ? mint : yellow),
        if (annotatedLive || cameraLive)
          _badge(annotatedLive ? 'YOLO ANNOTATIONS' : 'RAW CAMERA', sky),
      ]),
      const SizedBox(height: 15),
      Expanded(child: LayoutBuilder(builder: (context, size) {
        if (size.maxWidth < 850) {
          return Column(children: [
            SizedBox(height: size.maxHeight * 0.58, width: double.infinity, child: feed),
            const SizedBox(height: 12),
            Expanded(child: SizedBox(width: double.infinity, child: details)),
          ]);
        }
        return Row(children: [
          Expanded(flex: 7, child: feed),
          const SizedBox(width: 15),
          SizedBox(width: 295, child: details),
        ]);
      })),
    ]);
  }

  Widget _activityRow(ActivityEntry item) {
    final staying = item.label == 'Staying';
    final running = item.label == 'Running';
    final color = staying ? yellow : running ? red : sky;
    return Padding(padding: const EdgeInsets.symmetric(vertical: 7), child: Row(children: [
      Icon(staying ? Icons.report_problem_outlined : running ? Icons.directions_run : Icons.directions_walk,
          size: 19, color: color),
      const SizedBox(width: 14),
      Expanded(child: Text(item.label, style: const TextStyle(color: ink, fontWeight: FontWeight.w600))),
      Text(_clock(item.at), style: const TextStyle(color: muted, fontSize: 12)),
      const SizedBox(width: 14),
      _badge(staying ? 'STAYING' : running ? 'RUNNING' : 'WALKING', color),
    ]));
  }

  Widget _activityPage() => Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
    _sectionTitle('Activity intelligence', 'Real-time human activity classification from YOLO'),
    _box(child: Row(children: [
      const Icon(Icons.history_toggle_off_rounded, color: mint),
      const SizedBox(width: 12),
      Expanded(child: Text('${_activity.length} events in this session',
          style: const TextStyle(color: ink, fontWeight: FontWeight.w700))),
      TextButton.icon(onPressed: () => setState(_activity.clear),
          icon: const Icon(Icons.delete_sweep_outlined), label: const Text('Clear display')),
    ])),
    const SizedBox(height: 15),
    Expanded(child: _box(child: _activity.isEmpty
        ? const Center(child: Text('Waiting for /person_activity...', style: TextStyle(color: muted)))
        : ListView.separated(
            itemCount: _activity.length,
            separatorBuilder: (_, _) => const Divider(color: edge, height: 1),
            itemBuilder: (_, index) => _activityRow(_activity[index]),
          ))),
  ]);

  Widget _statusPage() => Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
    _sectionTitle('ROS system health', 'Live streams, retained data, and event-driven navigation'),
    Expanded(child: _box(child: ListView.separated(
      itemCount: topics.length,
      separatorBuilder: (_, _) => const Divider(color: edge, height: 1),
      itemBuilder: (context, index) {
        final topic = topics[index];
        final seen = _lastSeen[topic];
        final connected = _connection == 'Connected';
        final status = _onDemandCameraTopics.contains(topic) && connected
            ? 'ON DEMAND'
            : topicStatus(topic, seen, DateTime.now(), connected);
        final color = switch (status) {
          'LIVE' || 'AVAILABLE' || 'LOCALIZED' => mint,
          'DELAYED' || 'DISCONNECTED' => yellow,
          _ => muted,
        };
        return ListTile(
          contentPadding: const EdgeInsets.symmetric(horizontal: 12, vertical: 10),
          leading: Icon(Icons.sensors_rounded, size: 22, color: color),
          title: Text(topic, style: const TextStyle(color: ink, fontFamily: 'monospace', fontSize: 13)),
          subtitle: Text('${topicDescriptions[topic]}${seen == null ? '' : ' · Last received ${DateTime.now().difference(seen).inSeconds}s ago'}',
              style: const TextStyle(color: muted, fontSize: 12)),
          trailing: _badge(status, color),
        );
      },
    ))),
  ]);

  void _sendMapGoal(Offset? goal) {
    final channel = _channel;
    if (channel == null || _connection != 'Connected' || _amcl == null ||
        _resetRequestId != null || _resettingSimulation || _personWalking) return;
    final movePerson = _mapSelection == _MapSelection.person;
    final messenger = _messengerKey.currentState;
    messenger?.hideCurrentSnackBar();
    if (goal == null) {
      messenger?.showSnackBar(const SnackBar(content: Text('Choose a free cell in the map.')));
      return;
    }
    channel.sink.add(jsonEncode({
      'op': 'publish',
      'topic': movePerson ? _personCommandTopic : '/manual_goal_pose',
      'msg': {
        'header': {'frame_id': 'map'},
        'pose': {
          'position': {'x': goal.dx, 'y': goal.dy},
          'orientation': {'w': 1.0},
        },
      },
    }));
    setState(() {
      _mapSelection = _MapSelection.none;
      if (movePerson) {
        _personStatus = 'Checking the person destination…';
      } else {
        _awaitingManualGoal = false;
        _navigationGoal = goal;
        _personStatus = null;
      }
    });
    if (!movePerson) {
      messenger?.showSnackBar(const SnackBar(content: Text('Goal sent to the planner.')));
    }
  }

  void _resetRobot() {
    final channel = _channel;
    if (channel == null || _connection != 'Connected' || _resetRequestId != null ||
        _stoppingAll || _resettingSimulation || _personWalking) return;
    final id = 'reset-robot-${++_resetRequestCount}';
    setState(() {
      _resetRequestId = id;
      _mapSelection = _MapSelection.none;
    });
    _resetTimeout = Timer(const Duration(seconds: 68), () {
      if (_resetRequestId == id) {
        _finishRobotReset(false, 'Robot reset timed out. Check the Simulation log.');
      }
    });
    channel.sink.add(jsonEncode({
      'op': 'call_service', 'id': id, 'service': '/reset_robot',
      'args': <String, dynamic>{}, 'timeout': 65.0,
    }));
  }

  Future<void> _resetSimulation() async {
    if (!_canResetSimulation) return;
    final generation = ++_launchGeneration;
    setState(() {
      _resettingSimulation = true;
      _mapSelection = _MapSelection.none;
    });
    try {
      await _stopService('simulation');
      if (!mounted || generation != _launchGeneration) return;
      if (_processes.containsKey('simulation')) {
        _log('simulation', 'The previous simulation did not exit. Check its log.');
        return;
      }
      setState(() {
        _map = _amcl = _planned = _smoothed = null;
        _personOnMap = _actorOnMap = _navigationGoal = null;
        _camera = _onDemandCameraFrame = _annotated = null;
        _personStatus = _cycleState = _navigationState = _trackCameras = null;
        _mapRequestId = null;
        _measuredSpeed = null;
        _awaitingManualGoal = false;
        _lastSeen.clear();
        _activity.clear();
        _resetSpeedControl();
      });
      await _startService('simulation');
    } finally {
      if (mounted) setState(() => _resettingSimulation = false);
    }
  }

  void _finishRobotReset(bool success, String message) {
    if (!mounted) return;
    _resetTimeout?.cancel();
    setState(() {
      _resetRequestId = null;
      if (success) {
        _planned = null;
        _smoothed = null;
        _navigationGoal = null;
        _personStatus = null;
        _awaitingManualGoal = true;
        _lastSeen.remove('/planned_path');
        _lastSeen.remove('/smoothed_path');
      }
    });
    _messengerKey.currentState
      ?..hideCurrentSnackBar()
      ..showSnackBar(SnackBar(content: Text(message)));
  }

  Offset? _mapCoordinates(Map<String, dynamic> msg, Object? point) {
    final header = msg['header'];
    if (header is! Map || header['frame_id'] != 'map' || point is! Map) return null;
    final x = point['x'];
    final y = point['y'];
    if (x is! num || y is! num || !x.isFinite || !y.isFinite) return null;
    return Offset(x.toDouble(), y.toDouble());
  }

  String _meters(Offset point) =>
      '(${point.dx.toStringAsFixed(2)}, ${point.dy.toStringAsFixed(2)}) m';

  void _resetSpeedControl() {
    _speedReplyTimeout?.cancel();
    _speedRequestId = null;
    _pendingSpeed = null;
    _activeSpeedLimit = null;
    _driveSpeedLimit = null;
    _speedInput.clear();
    _lastSpeedQuery = null;
    _speedError = null;
  }

  void _pollSpeedLimit() {
    if (pages[_page].$1 != 'Map' || _speedRequestId != null) return;
    final last = _lastSpeedQuery;
    if (last == null || DateTime.now().difference(last) >= const Duration(seconds: 6)) {
      _requestSpeedLimit();
    }
  }

  void _requestSpeedLimit({double? limit}) {
    final channel = _channel;
    if (channel == null || _connection != 'Connected' || _stoppingAll || _pendingSpeed != null) {
      return;
    }

    final id = 'robot-speed-${++_speedRequestCount}';
    _speedReplyTimeout?.cancel();
    setState(() {
      _speedRequestId = id;
      _pendingSpeed = limit;
      _lastSpeedQuery = DateTime.now();
      if (limit != null) _speedError = null;
    });
    _speedReplyTimeout = Timer(const Duration(seconds: 5), () {
      if (!mounted || _speedRequestId != id) return;
      setState(() {
        _speedRequestId = null;
        _pendingSpeed = null;
        _activeSpeedLimit = null;
        if (limit != null) _speedError = 'Speed update timed out. Checking the controller.';
      });
    });
    channel.sink.add(jsonEncode({
      'op': 'call_service',
      'id': id,
      'timeout': 3.0,
      'service': '$robotController/${limit == null ? 'get_parameters' : 'set_parameters_atomically'}',
      'args': limit == null
          ? {'names': ['speed_limit', 'drive_linear_max']}
          : {'parameters': [
              {'name': 'speed_limit', 'value': {'type': 3, 'double_value': limit}},
            ]},
    }));
  }

  void _handleSpeedResponse(Map<dynamic, dynamic> reply) {
    if (!mounted) return;
    _speedReplyTimeout?.cancel();
    final requested = _pendingSpeed;
    final values = reply['values'];
    final response = reply['result'] == true && values is Map ? values : null;
    setState(() {
      _speedRequestId = null;
      _pendingSpeed = null;
      if (requested != null) {
        final result = response?['result'];
        if (result is Map && result['successful'] == true) {
          _activeSpeedLimit = requested;
          _speedInput.clear();
        } else {
          final reason = result is Map ? result['reason'] : null;
          _speedError = reason is String && reason.isNotEmpty
              ? reason : 'The controller did not accept the speed change.';
        }
        return;
      }
      final parameters = response?['values'];
      if (parameters is List && parameters.isNotEmpty) {
        final limit = _rosDouble(parameters.first);
        if (limit != null && limit >= 0) {
          _activeSpeedLimit = limit;
          _driveSpeedLimit = parameters.length >= 2 ? _rosDouble(parameters[1]) : null;
          return;
        }
      }
      _activeSpeedLimit = null;
    });
  }

  double? _rosDouble(Object? parameter) {
    if (parameter is! Map || parameter['type'] != 3) return null;
    final value = parameter['double_value'];
    return value is num && value.isFinite ? value.toDouble() : null;
  }

  Widget _robotSpeedControl() {
    final active = _activeSpeedLimit;
    final driveLimit = _driveSpeedLimit;
    final measured = _connection == 'Connected' && _active('/odom') ? _measuredSpeed : null;
    final cycleStatus = switch (_cycleState) {
      'waiting_first' => 'Waiting for the person at the first stop.',
      'approaching_first' => 'Driving to the first person stop.',
      'waiting_second' => 'Waiting for the person to walk to the second stop and stand still.',
      'approaching_second' => 'Driving to the second person stop.',
      'returning' => 'Returning to the starting position.',
      'complete' => 'Automatic run complete. Robot is back at the start.',
      _ => null,
    };
    final status = _connection == 'Connected' ? switch (_navigationState) {
      'goal_reached' => cycleStatus == null && !_personWalking
          ? 'Goal reached. Set a new goal to move again.' : null,
      'waiting_for_goal' => 'Waiting for a navigation goal.',
      'paused' => 'Route paused. Apply a positive speed to resume.',
      'waiting_for_localization' => 'Waiting for localization.',
      'controller_stopped' => 'The controller is stopped.',
      _ => null,
    } : null;
    final input = _speedInput.text.trim();
    final selected = double.tryParse(input);
    final valid = selected != null && selected.isFinite && selected >= 0;
    final editable = active != null && _connection == 'Connected' && !_stoppingAll &&
        _pendingSpeed == null;
    final error = input.isNotEmpty && !valid ? 'Enter a finite speed of 0 or more.' : _speedError;
    return Wrap(
      spacing: 8,
      runSpacing: 4,
      crossAxisAlignment: WrapCrossAlignment.center,
      children: [
        SizedBox(
          width: 200,
          child: TextField(
            controller: _speedInput,
            enabled: editable,
            keyboardType: const TextInputType.numberWithOptions(decimal: true),
            decoration: const InputDecoration(labelText: 'Robot speed limit (m/s)', isDense: true),
            onChanged: (_) => setState(() => _speedError = null),
          ),
        ),
        OutlinedButton(
          onPressed: editable && valid && selected != active
              ? () => _requestSpeedLimit(limit: selected)
              : null,
          child: Text(_pendingSpeed == null ? 'Apply speed' : 'Applying…'),
        ),
        Text(
          error ?? (active == null
              ? 'Waiting for the speed controller'
              : 'Selected limit $active m/s'),
          style: TextStyle(color: error == null ? muted : red, fontSize: 12),
        ),
        if (driveLimit != null && active != null && active > driveLimit)
          Text('Drive limit ${driveLimit.toStringAsFixed(2)} m/s'),
        Text(measured == null ? 'Measured speed unavailable' : 'Measured ${measured.toStringAsFixed(2)} m/s'),
        if (_connection == 'Connected' && cycleStatus != null)
          Text(cycleStatus, style: const TextStyle(color: ink, fontSize: 12)),
        if (status != null) Text(status, style: const TextStyle(color: muted, fontSize: 12)),
      ],
    );
  }

  Widget _mapPage() {
    final connected = _connection == 'Connected';
    final actor = connected && _active(_actorMapTopic) ? _actorOnMap : null;
    final cameraPerson = connected && _active('/person_map') ? _personOnMap : null;
    final manualPerson = _personWalking || _cycleState == 'approaching_placed_person' ||
        _cycleState == 'person_visited';
    final useActor = actor != null && (manualPerson || cameraPerson == null);
    final person = useActor ? actor : cameraPerson;
    final goal = _navigationGoal;
    final canSelect = connected && _map != null && _amcl != null && !_personWalking &&
        !_resettingSimulation && !_stoppingAll && _resetRequestId == null;
    final instruct = switch (_mapSelection) {
      _MapSelection.robot => 'Click a free cell to send the robot there.',
      _MapSelection.person => 'Click free floor for the person to walk to and stay.',
      _MapSelection.none => _personStatus ?? switch (_cycleState) {
          'person_preparing' => 'Stopping the robot for the person move.',
          'person_walking' => 'The person is walking. The robot is waiting.',
          'approaching_placed_person' => 'The person is staying. The robot is approaching.',
          'person_visited' => 'The robot reached the approach point.',
          _ => _amcl == null
              ? 'Waiting for the robot to localize.'
              : 'Choose a robot goal or move the person.',
        },
    };
    return Column(crossAxisAlignment: CrossAxisAlignment.start, children: [
    _sectionTitle('Navigation map', 'Person position and robot routes'),
    Wrap(spacing: 14, runSpacing: 4, children: [
      const Text('Red dashed · Planned', style: TextStyle(color: red, fontSize: 12)),
      const Text('Green solid · Smoothed',
          style: TextStyle(color: smoothRouteColor, fontSize: 12)),
      const Text('Blue circle · Robot', style: TextStyle(color: sky, fontSize: 12)),
      Text(person == null ? 'Live person · Waiting for position'
          : 'Orange diamond · ${useActor ? 'Gazebo person' : 'Live person'} ${_meters(person)}',
          style: const TextStyle(color: personMarkColor, fontSize: 12)),
      Text(goal == null ? 'Navigation goal · Waiting' : 'Cross · Last navigation goal ${_meters(goal)}',
          style: const TextStyle(color: mint, fontSize: 12)),
    ]),
    Wrap(spacing: 12, runSpacing: 4, crossAxisAlignment: WrapCrossAlignment.center, children: [
      OutlinedButton(
        onPressed: canSelect ? () => setState(() => _mapSelection =
            _mapSelection == _MapSelection.robot ? _MapSelection.none : _MapSelection.robot) : null,
        child: Text(_mapSelection == _MapSelection.robot ? 'Cancel goal selection' : 'Set navigation goal'),
      ),
      OutlinedButton(
        onPressed: canSelect && actor != null ? () => setState(() => _mapSelection =
            _mapSelection == _MapSelection.person ? _MapSelection.none : _MapSelection.person) : null,
        child: Text(_mapSelection == _MapSelection.person ? 'Cancel person placement' : 'Move person'),
      ),
      OutlinedButton(
        onPressed: connected && _map != null && !_personWalking && !_resettingSimulation &&
            !_stoppingAll && _resetRequestId == null ? _resetRobot : null,
        child: Text(_resetRequestId == null ? 'Reset robot' : 'Resetting robot…'),
      ),
      Tooltip(
        message: _states['simulation'] == 'External'
            ? 'Restart the simulation from its terminal.'
            : 'Restart Gazebo and restore the starting scene.',
        child: OutlinedButton(
          onPressed: _canResetSimulation ? () => unawaited(_resetSimulation()) : null,
          child: Text(_resettingSimulation ? 'Resetting simulation…' : 'Reset simulation'),
        ),
      ),
    ]),
    Padding(
      padding: const EdgeInsets.only(top: 5),
      child: Text(instruct, style: const TextStyle(color: muted, fontSize: 12)),
    ),
    _robotSpeedControl(),
    const SizedBox(height: 12),
    Expanded(child: _box(child: _map == null
        ? const Center(child: Padding(padding: EdgeInsets.all(20), child: Text(
            'Waiting for the map publisher. Check Simulation in the Launcher.',
            textAlign: TextAlign.center, style: TextStyle(color: muted))))
        : LayoutBuilder(builder: (context, dimensions) {
            final size = Size(dimensions.maxWidth, dimensions.maxHeight);
            final painter = OccupancyPainter(
              _map!, _amcl, _planned, _smoothed, person: person, goal: goal,
            );
            return InteractiveViewer(
              minScale: .5, maxScale: 7,
              child: GestureDetector(
                behavior: HitTestBehavior.opaque,
                onTapUp: canSelect && _mapSelection != _MapSelection.none
                    ? (tap) => _sendMapGoal(painter.goalAt(tap.localPosition, size))
                    : null,
                child: SizedBox.fromSize(
                  size: size, child: CustomPaint(painter: painter),
                ),
              ),
            );
          }))),
  ]);
  }
}

class OccupancyPainter extends CustomPainter {
  final Map<String, dynamic> map;
  final Map<String, dynamic>? pose;
  final Map<String, dynamic>? planned;
  final Map<String, dynamic>? smoothed;
  final Offset? person;
  final Offset? goal;

  OccupancyPainter(this.map, this.pose, this.planned, this.smoothed, {
    this.person, this.goal,
  });

  ({int width, int height, double resolution, double unit, Offset origin,
    Offset offset, List<dynamic> cells})? _layout(Size size) {
    final info = map['info'];
    final cells = map['data'];
    if (info is! Map || cells is! List) return null;
    final w = (info['width'] as num?)?.toInt() ?? 0;
    final h = (info['height'] as num?)?.toInt() ?? 0;
    final resolution = (info['resolution'] as num?)?.toDouble() ?? 0;
    if (w <= 0 || h <= 0 || resolution <= 0 || cells.length < w * h || size.isEmpty) {
      return null;
    }
    final origin = info['origin'];
    final pos = origin is Map ? origin['position'] : null;
    final ox = pos is Map ? (pos['x'] as num?)?.toDouble() ?? 0 : 0.0;
    final oy = pos is Map ? (pos['y'] as num?)?.toDouble() ?? 0 : 0.0;
    final unit = math.min(size.width / w, size.height / h);
    return (
      width: w, height: h, resolution: resolution, unit: unit, cells: cells,
      origin: Offset(ox, oy),
      offset: Offset((size.width - w * unit) / 2, (size.height - h * unit) / 2),
    );
  }

  Offset? goalAt(Offset point, Size size) {
    final grid = _layout(size);
    if (grid == null) return null;
    final pixel = (point - grid.offset) / grid.unit;
    final column = pixel.dx.floor();
    final row = grid.height - 1 - pixel.dy.floor();
    if (column < 0 || column >= grid.width || row < 0 || row >= grid.height) {
      return null;
    }
    final occupancy = grid.cells[row * grid.width + column];
    if (occupancy is! num || occupancy < 0 || occupancy >= 50) return null;
    return grid.origin + Offset(column + 0.5, row + 0.5) * grid.resolution;
  }

  @override
  void paint(Canvas canvas, Size size) {
    final grid = _layout(size);
    if (grid == null) return;
    final w = grid.width;
    final h = grid.height;
    final unit = grid.unit;
    final left = grid.offset.dx;
    final top = grid.offset.dy;
    canvas.drawRect(Rect.fromLTWH(left, top, w * unit, h * unit), Paint()..color = Colors.grey.shade700);
    final free = Paint()..color = const Color(0xFFF5F7F9);
    final occupied = Paint()..color = const Color(0xFF1A2533);
    final stride = math.max(1, (math.max(w, h) / 400).ceil());
    for (var y = 0; y < h; y += stride) {
      for (var x = 0; x < w; x += stride) {
        final value = (grid.cells[y * w + x] as num).toInt();
        if (value < 0) continue;
        canvas.drawRect(
          Rect.fromLTWH(left + x * unit,
              top + (h - y - stride) * unit,
              stride * unit, stride * unit),
          value >= 50 ? occupied : free,
        );
      }
    }
    Offset pixel(double x, double y) => Offset(
      left + (x - grid.origin.dx) / grid.resolution * unit,
      top + (h - (y - grid.origin.dy) / grid.resolution) * unit,
    );
    void drawPath(Map<String, dynamic>? msg, Color color, {bool dashed = false}) {
      final poses = msg?['poses'];
      if (poses is! List || poses.isEmpty) return;
      final line = Path();
      var first = true;
      for (final item in poses) {
        if (item is! Map) continue;
        final p = item['pose'];
        final position = p is Map ? p['position'] : null;
        if (position is! Map) continue;
        final x = (position['x'] as num?)?.toDouble();
        final y = (position['y'] as num?)?.toDouble();
        if (x == null || y == null) continue;
        final pt = pixel(x, y);
        if (first) { line.moveTo(pt.dx, pt.dy); first = false; }
        else { line.lineTo(pt.dx, pt.dy); }
      }
      final paint = Paint()
        ..color = color
        ..strokeWidth = dashed ? 2.0 : 3.5
        ..style = PaintingStyle.stroke;
      if (!dashed) {
        canvas.drawPath(line, paint);
        return;
      }
      for (final segment in line.computeMetrics()) {
        for (var start = 0.0; start < segment.length; start += 10) {
          canvas.drawPath(segment.extractPath(start, math.min(start + 6, segment.length)), paint);
        }
      }
    }
    drawPath(smoothed, smoothRouteColor);
    drawPath(planned, red, dashed: true);
    final target = goal;
    if (target != null) {
      final point = pixel(target.dx, target.dy);
      final marker = Paint()..color = mint..strokeWidth = 2.5;
      canvas.drawLine(point - const Offset(7, 0), point + const Offset(7, 0), marker);
      canvas.drawLine(point - const Offset(0, 7), point + const Offset(0, 7), marker);
    }
    final detection = person;
    if (detection != null) {
      final point = pixel(detection.dx, detection.dy);
      final diamond = Path()
        ..moveTo(point.dx, point.dy - 10)
        ..lineTo(point.dx + 10, point.dy)
        ..lineTo(point.dx, point.dy + 10)
        ..lineTo(point.dx - 10, point.dy)
        ..close();
      // An outline keeps the goal cross visible when the person and goal coincide.
      canvas.drawPath(diamond, Paint()
        ..color = personMarkColor..style = PaintingStyle.stroke..strokeWidth = 2.5);
    }
    final poseOuter = pose?['pose'];
    final robot = poseOuter is Map ? poseOuter['pose'] : null;
    final robotPos = robot is Map ? robot['position'] : null;
    if (robotPos is Map) {
      final x = (robotPos['x'] as num?)?.toDouble();
      final y = (robotPos['y'] as num?)?.toDouble();
      if (x != null && y != null) {
        final point = pixel(x, y);
        canvas.drawCircle(point, 7, Paint()..color = sky);
        canvas.drawCircle(point, 10, Paint()
          ..color = sky..strokeWidth = 2..style = PaintingStyle.stroke);
      }
    }
  }

  @override
  bool shouldRepaint(covariant OccupancyPainter oldDelegate) =>
      oldDelegate.map != map ||
      oldDelegate.pose != pose ||
      oldDelegate.planned != planned ||
      oldDelegate.smoothed != smoothed ||
      oldDelegate.person != person ||
      oldDelegate.goal != goal;
}

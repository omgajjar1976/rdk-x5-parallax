"""Webots <-> ROS 2 bridge for the ego car. The laptop is only the world: everything that drives comes in on /hil/cmd_drive.

Publishes  /hil/stereo/{left,right}/image_raw (bgr8) + camera_info, /clock (sim time),
           /hil/ego/speed (m/s, the car's speedometer: the planner needs its own speed),
           /hil/ground_truth/odom (world frame, for scoring only - the RDK must not use it for driving)
           /hil/ground_truth/depth (32FC1 metres, planar Z, pixel-aligned with the left image, same stamp; scoring only)
Subscribes /hil/cmd_drive  ackermann_msgs/AckermannDriveStamped  (speed m/s, steering_angle rad)
Safety     no command for CMD_TIMEOUT_S, or a commanded speed of 0 -> full brake; speed and steering clamped.
Scoring    env HIL_GT_LOG=<file>: one JSON line per camera frame with the true pose of the ego car and of every
           pedestrian / scripted / SUMO vehicle within 80 m, plus the command in force. Laptop file only.
Test end   env HIL_END_STOPPED_S=<s>: quit the sim once the ego has driven and then stood still that long (sim time);
           env HIL_END_Y=<y>: quit once the ego has passed that y (city: the straight ends near -62).
Latency    env HIL_LAT_LOG=<file>: for the first command carrying each image's stamp, image-to-command in sim and wall ms."""
import array, json, math, os, sys, time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Time
from vehicle import Driver
from sensor_msgs.msg import Image, CameraInfo
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Float32

CAM_PERIOD_MS = 66                  # ~15 Hz stereo
CMD_TIMEOUT_S = 0.5                 # watchdog
MAX_SPEED_MPS = 30 / 3.6
MAX_STEER_RAD = 0.5
BASELINE_M = 0.08                   # must match make_world.py
IO_PERIOD_S = 0.02                  # /clock + command polling at 50 Hz, not every physics step (was the HIL bottleneck)

d = Driver()
cams = {'left': d.getDevice('left_camera'), 'right': d.getDevice('right_camera')}
for c in cams.values():
    c.enable(CAM_PERIOD_MS)
W, H = cams['left'].getWidth(), cams['left'].getHeight()
depth_gt = d.getDevice('depth_gt')   # None in worlds built before the RangeFinder was added
if depth_gt:
    depth_gt.enable(CAM_PERIOD_MS)
    assert (depth_gt.getWidth(), depth_gt.getHeight()) == (W, H), 'depth_gt must match left_camera'
FX = (W / 2) / math.tan(cams['left'].getFov() / 2)
ego = d.getSelf()                   # needs supervisor TRUE on the car

rclpy.init()
node = rclpy.create_node('webots_hil_bridge')
pub_img = {k: node.create_publisher(Image, f'/hil/stereo/{k}/image_raw', qos_profile_sensor_data) for k in cams}
# HIL_NV12=1: send the pair as ONE stacked NV12 image (half the bytes), converted here with the board's own function
NV12 = os.environ.get('HIL_NV12') == '1'
if NV12:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'src'))
    from stereo_geom import bgr_pair_to_nv12
    pub_nv12 = node.create_publisher(Image, '/hil/stereo/nv12/image_raw', qos_profile_sensor_data)
pub_info = {k: node.create_publisher(CameraInfo, f'/hil/stereo/{k}/camera_info', qos_profile_sensor_data) for k in cams}
pub_clock = node.create_publisher(Clock, '/clock', 10)
pub_speed = node.create_publisher(Float32, '/hil/ego/speed', 10)   # the car's own speedometer: a sensor, not scoring truth
pub_gt = node.create_publisher(Odometry, '/hil/ground_truth/odom', 10)
pub_depth = node.create_publisher(Image, '/hil/ground_truth/depth', qos_profile_sensor_data)

cmd = {'speed': 0.0, 'steer': 0.0, 't': -1e9}
wall_sent = {}                      # image stamp (sec, nanosec) -> wall time it was published
lat_log = open(os.environ['HIL_LAT_LOG'], 'w') if os.environ.get('HIL_LAT_LOG') else None
lat_seen = set()


def on_cmd(msg):
    key = (msg.header.stamp.sec, msg.header.stamp.nanosec)       # the stamp of the IMAGE the command is based on
    if lat_log and key in wall_sent and key not in lat_seen:      # first command that carries this image
        lat_seen.add(key)
        lat_log.write(json.dumps({'image': round(key[0] + key[1] * 1e-9, 3), 'sim_ms': round((d.getTime() - key[0] - key[1] * 1e-9) * 1e3, 1),
                                  'wall_ms': round((time.monotonic() - wall_sent[key]) * 1e3, 1)}) + '\n')
        lat_log.flush()
    cmd['speed'] = min(max(msg.drive.speed, 0.0), MAX_SPEED_MPS)
    cmd['steer'] = min(max(msg.drive.steering_angle, -MAX_STEER_RAD), MAX_STEER_RAD)
    cmd['t'] = d.getTime()
# depth 1: only the NEWEST command matters. One is read per IO period, so with a queue of 10 a faster sender made the car
# act on old commands (return path 140 -> 240 ms sim once the board sent each decision at once)
node.create_subscription(AckermannDriveStamped, '/hil/cmd_drive', on_cmd, 1)

def camera_info(side, stamp):
    m = CameraInfo()
    m.header.stamp, m.header.frame_id = stamp, f'{side}_camera_optical'
    m.width, m.height, m.distortion_model = W, H, 'plumb_bob'
    cx, cy = W / 2, H / 2
    m.d = [0.0] * 5
    m.k = [FX, 0.0, cx, 0.0, FX, cy, 0.0, 0.0, 1.0]
    m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    tx = -FX * BASELINE_M if side == 'right' else 0.0   # standard stereo projection
    m.p = [FX, 0.0, cx, tx, 0.0, FX, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return m

def quat_from_matrix(r):
    r = np.array(r).reshape(3, 3)
    w = math.sqrt(max(0.0, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + r[0, 0] - r[1, 1] - r[2, 2])) / 2, r[2, 1] - r[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - r[0, 0] + r[1, 1] - r[2, 2])) / 2, r[0, 2] - r[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - r[0, 0] - r[1, 1] + r[2, 2])) / 2, r[1, 0] - r[0, 1])
    return x, y, z, w

ACTOR_DEFS = ['HIL_PED_A', 'HIL_PED_B', 'WEBOTS_VEHICLE1'] + [f'SUMO_VEHICLE{i}' for i in range(150)]
gt_log = open(os.environ['HIL_GT_LOG'], 'w') if os.environ.get('HIL_GT_LOG') else None
END_STOPPED_S = float(os.environ.get('HIL_END_STOPPED_S', '0'))
END_Y = float(os.environ['HIL_END_Y']) if os.environ.get('HIL_END_Y') else None
END_AFTER_M = float(os.environ['HIL_END_AFTER_M']) if os.environ.get('HIL_END_AFTER_M') else None   # once driven this far
driven_m, last_at = 0.0, None
END_X = float(os.environ['HIL_END_X']) if os.environ.get('HIL_END_X') else None     # past this x (end of the first bend)
# fault test: HIL_BLANK_CAM=<from>,<to> (sim s): send no camera images in that window (clock and speedometer go on)
BLANK = [float(v) for v in os.environ.get('HIL_BLANK_CAM', '').split(',') if v]
drove, still_since = False, None
next_cam, next_io, braking = 0.0, 0.0, None
SAVE_DIR, saved = os.environ.get('HIL_SAVE_FRAMES'), 0     # <folder>: keep every 4th left image as <sim ms>.jpg (debugging)
# HIL_MOVIE=<absolute .mp4 path>: record the 3D view with Webots' own recorder (nothing else of the desktop is captured).
# It plays in SIMULATOR time, so it looks faster than the run did on the wall clock.
MOVIE = os.environ.get('HIL_MOVIE')
if MOVIE:
    d.movieStartRecording(MOVIE, 1920, 1080, 0, 90, 1, False)


def quit_sim():
    if MOVIE:                                   # the file is only written while the simulation keeps stepping
        d.setCruisingSpeed(0.0); d.setBrakeIntensity(1.0)
        d.movieStopRecording()
        for _ in range(60000):
            if d.movieIsReady() or d.movieFailed() or d.step() == -1:
                break
        node.get_logger().info('movie %s: %s' % ('FAILED' if d.movieFailed() else 'written', MOVIE))
    d.simulationQuit(0)
PROF = os.environ.get('HIL_PROF') == '1'   # wall-time breakdown lines, for link tests only
prof = {'step': 0.0, 'convert': 0.0, 'publish': 0.0, 'other': 0.0}; prof_t0, prof_next = time.perf_counter(), 10.0   # wall-time breakdown
while True:
    _a = time.perf_counter()
    if d.step() == -1:
        break
    prof['step'] += time.perf_counter() - _a
    t = d.getTime()
    stamp = Time(sec=int(t), nanosec=int((t % 1) * 1e9))
    if t + 1e-9 >= next_io:
        next_io += IO_PERIOD_S
        pub_clock.publish(Clock(clock=stamp))
        kmh = d.getCurrentSpeed()
        pub_speed.publish(Float32(data=kmh / 3.6 if math.isfinite(kmh) else 0.0))
        rclpy.spin_once(node, timeout_sec=0)

    if END_Y is not None and ego.getPosition()[1] < END_Y:
        node.get_logger().info('test end: ego passed y %.0f at sim %.1f s' % (END_Y, t))
        quit_sim()
        break
    if END_AFTER_M is not None:
        at = ego.getPosition()[:2]
        driven_m += math.dist(at, last_at) if last_at else 0.0
        last_at = list(at)
        if driven_m >= END_AFTER_M:
            node.get_logger().info('test end: ego drove %.0f m at sim %.1f s' % (driven_m, t))
            quit_sim()
            break
    if END_X is not None and ego.getPosition()[0] > END_X:
        node.get_logger().info('test end: ego passed x %.0f at sim %.1f s' % (END_X, t))
        quit_sim()
        break
    if END_STOPPED_S:
        speed_now = math.hypot(*ego.getVelocity()[:2])
        drove = drove or speed_now > 1.0
        still_since = (t if still_since is None else still_since) if drove and speed_now < 0.1 else None
        if still_since is not None and t - still_since >= END_STOPPED_S:
            node.get_logger().info('test end: ego stood still for %.0f s at sim %.1f s' % (END_STOPPED_S, t))
            quit_sim()
            break
    stale = t - cmd['t'] > CMD_TIMEOUT_S
    if stale or cmd['speed'] < 0.05:
        d.setCruisingSpeed(0.0); d.setBrakeIntensity(1.0)
    else:
        d.setBrakeIntensity(0.0); d.setCruisingSpeed(cmd['speed'] * 3.6)
        d.setSteeringAngle(-cmd['steer'])          # AckermannDrive: left positive; Webots: right positive
    if stale != braking:
        node.get_logger().info('no command from the board: brake held (normal until the board is up, and after it stops)' if stale else 'commands from the board: driving')
        braking = stale

    if t + 1e-9 >= next_cam:
        next_cam += CAM_PERIOD_MS / 1000
        wall_sent[(stamp.sec, stamp.nanosec)] = time.monotonic()
        if len(wall_sent) > 300:
            del wall_sent[next(iter(wall_sent))]
        eyes = {}
        for side, c in ({} if BLANK and BLANK[0] <= t < BLANK[1] else cams).items():
            raw = c.getImage()
            if raw is None:
                continue
            _b = time.perf_counter()
            bgr = np.frombuffer(raw, np.uint8).reshape(H, W, 4)[:, :, :3]
            if SAVE_DIR and side == 'left':
                saved += 1
                if saved % 4 == 0:
                    import cv2
                    cv2.imwrite(os.path.join(SAVE_DIR, f'{int(t * 1000):07d}.jpg'), bgr)
            if NV12:
                eyes[side] = bgr
                pub_info[side].publish(camera_info(side, stamp))
                prof['convert'] += time.perf_counter() - _b
                continue
            m = Image()
            m.header.stamp, m.header.frame_id = stamp, f'{side}_camera_optical'
            m.height, m.width, m.encoding, m.step = H, W, 'bgr8', W * 3
            m.data = np.ascontiguousarray(bgr).tobytes()
            _c = time.perf_counter(); prof['convert'] += _c - _b
            pub_img[side].publish(m); pub_info[side].publish(camera_info(side, stamp))
            prof['publish'] += time.perf_counter() - _c
        if len(eyes) == 2:
            _b = time.perf_counter()
            m = Image()
            m.header.stamp, m.header.frame_id = stamp, 'left_camera_optical'
            m.height, m.width, m.encoding, m.step = 2 * H, W, 'nv12', W
            m.data = array.array('B', bgr_pair_to_nv12(eyes['left'], eyes['right']).tobytes())   # array: no per-byte check
            _c = time.perf_counter(); prof['convert'] += _c - _b
            pub_nv12.publish(m)
            prof['publish'] += time.perf_counter() - _c
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'world', 'ego'
        p = ego.getPosition(); o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = p
        q = quat_from_matrix(ego.getOrientation())
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        v = ego.getVelocity(); o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = v[:3]
        pub_gt.publish(o)
        if gt_log:
            r = ego.getOrientation()
            actors = []
            for name in ACTOR_DEFS:
                node_ = d.getFromDef(name)       # SUMO cars appear and disappear, so look up each time
                if node_ is None:
                    continue
                q_, m_ = node_.getPosition(), node_.getOrientation()
                if math.hypot(q_[0] - p[0], q_[1] - p[1]) <= 80:
                    actors.append({'id': name, 'x': round(q_[0], 3), 'y': round(q_[1], 3), 'yaw': round(math.atan2(m_[3], m_[0]), 3)})
            gt_log.write(json.dumps({'t': round(t, 3), 'x': round(p[0], 3), 'y': round(p[1], 3), 'yaw': round(math.atan2(r[3], r[0]), 3),
                                     'v': round(math.hypot(v[0], v[1]), 3), 'cmd': round(cmd['speed'], 2), 'stale': stale, 'actors': actors}) + '\n')
            gt_log.flush()
        raw = depth_gt.getRangeImage(data_type='buffer') if depth_gt else None   # ctypes float* (W*H)
        if raw:
            m = Image()
            m.header.stamp, m.header.frame_id = stamp, 'left_camera_optical'
            m.height, m.width, m.encoding, m.step = H, W, '32FC1', W * 4   # +inf = beyond range (REP 118)
            m.data = np.ctypeslib.as_array(raw, shape=(H * W,)).astype(np.float32).tobytes()
            pub_depth.publish(m)
    if PROF and t >= prof_next:
        wall = time.perf_counter() - prof_t0
        node.get_logger().info('PROF sim %.1f wall %.1f | step %.1f convert %.1f publish %.1f s' % (t, wall, prof['step'], prof['convert'], prof['publish']))
        prof_next += 10.0

node.destroy_node(); rclpy.shutdown()

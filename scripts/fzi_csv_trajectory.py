#!/usr/bin/env python3
"""ROS1 Noetic: guarded FJT -> FZI Cartesian PoseStamped playback.
Offline functions intentionally import no ROS modules.
Not a safety-rated controller or collision planner.
"""
import csv
import math
import os
import sys
import time
import threading
import xml.etree.ElementTree as ET
import numpy as np


class GuardError(RuntimeError):
    pass


def require(ok, msg):
    if not ok:
        raise GuardError(msg)


def vec(value, n):
    a = np.asarray(value, dtype=float)
    require(a.shape == (n,) and np.isfinite(a).all(), 'Invalid vector: %s' % value)
    return a


def named_start_pose(joints, mapping):
    require(isinstance(joints, (list, tuple)) and len(joints) == 7
            and all(isinstance(j, str) and j for j in joints)
            and len(set(joints)) == 7, 'Need seven distinct joint names')
    require(isinstance(mapping, dict) and set(mapping) == set(joints),
            'joint_pose must contain exactly the configured seven joint names')
    return vec([mapping[j] for j in joints], 7)


def unit(q):
    q = vec(q, 4)
    n = np.linalg.norm(q)
    require(abs(n - 1) < 0.01, 'Quaternion is not unit length: %s' % q)
    return q / n


def qmul(a, b):
    return np.r_[a[3]*b[:3] + b[3]*a[:3] + np.cross(a[:3], b[:3]),
                 a[3]*b[3] - np.dot(a[:3], b[:3])]


def qinv(q):
    return q * np.array([-1., -1., -1., 1.])


def rotate(q, v):
    return qmul(qmul(q, np.r_[v, 0.]), qinv(q))[:3]


def rpy_quat(rpy):
    r, p, y = rpy / 2
    return unit(qmul(qmul(np.array([0, 0, math.sin(y), math.cos(y)]),
                          np.array([0, math.sin(p), 0, math.cos(p)])),
                     np.array([math.sin(r), 0, 0, math.cos(r)])))


def angle(a, b):
    return 2 * math.acos(min(1., abs(float(np.dot(a, b)))))


def slerp(a, b, u):
    dot = float(np.dot(a, b))
    if dot < 0:
        b, dot = -b, -dot
    dot = min(1., dot)
    if dot > .9995:
        q = a + u*(b-a)
        return q / np.linalg.norm(q)
    theta = math.acos(dot)
    return (math.sin((1-u)*theta)*a + math.sin(u*theta)*b) / math.sin(theta)


def fixed_world_from_base(urdf_path, world, base):
    require(os.path.isfile(urdf_path), 'Expanded source URDF required: %s' % urdf_path)
    root = ET.parse(urdf_path).getroot()
    return fixed_world_from_base_root(root, world, base)


def fixed_world_from_base_xml(urdf_xml, world, base):
    require(isinstance(urdf_xml, str) and urdf_xml.strip(), 'Expanded source URDF XML required')
    return fixed_world_from_base_root(ET.fromstring(urdf_xml), world, base)


def fixed_world_from_base_root(root, world, base):
    require(root.tag == 'robot', 'Expected expanded URDF robot element')
    by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
    chain, seen, current = [], set(), base
    while current != world:
        require(current not in seen and current in by_child, 'No fixed chain from %s to %s' % (world, base))
        seen.add(current)
        j = by_child[current]
        require(j.get('type') == 'fixed', 'Non-fixed joint in source frame chain: %s' % j.get('name'))
        origin = j.find('origin')
        xyz = vec([float(x) for x in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()], 3)
        rpy = vec([float(x) for x in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()], 3)
        chain.append((xyz, rpy_quat(rpy)))
        current = j.find('parent').get('link')
    t, q = np.zeros(3), np.array([0., 0., 0., 1.])
    for xyz, rot in reversed(chain):
        t, q = t + rotate(q, xyz), unit(qmul(q, rot))
    return t, q


def resolve_source_transform(urdf_path, urdf_xml, world, base, execute):
    if urdf_path:
        return fixed_world_from_base(urdf_path, world, base)
    require(not execute, 'CSV execution requires source_urdf:=/path/to/verified_optimizer.urdf; auto Xacro is preview-only')
    return fixed_world_from_base_xml(urdf_xml, world, base)


def read_path(filename, t, q, z_offset, max_step, max_angle):
    require(os.path.isfile(filename), 'CSV file not found: %s' % filename)
    required = ['index', 'distance_m', 'x', 'y', 'z', 'tool_qx', 'tool_qy', 'tool_qz', 'tool_qw']
    jcols = ['q_%d' % i for i in range(1, 8)]
    rows = []
    with open(filename, encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        require(reader.fieldnames and set(required + jcols).issubset(reader.fieldnames),
                'CSV must contain: ' + ', '.join(required + jcols))
        for r in reader:
            a = vec([float(r[k]) for k in required], len(required))
            jq = vec([float(r[k]) for k in jcols], 7)
            require(a[0].is_integer() and a[1] >= 0, 'Invalid index/distance_m')
            p = a[2:5] + np.array([0., 0., z_offset])
            quat = unit(a[5:9])
            pose = (rotate(qinv(q), p - t), unit(qmul(qinv(q), quat)))
            if rows:
                prev = rows[-1]
                require(a[0] > prev[0] and a[1] >= prev[1], 'CSV indices/distance must increase in file order')
                dp, da = errors(prev[2], pose)
                require(dp <= max_step and da <= max_angle, 'CSV discontinuity at index %d: %.4f m / %.4f rad' % (a[0], dp, da))
            rows.append((int(a[0]), float(a[1]), pose, jq))
    require(len(rows) >= 2, 'CSV requires at least two rows')
    return rows


def errors(a, b):
    return float(np.linalg.norm(a[0]-b[0])), angle(a[1], b[1])


def interpolate(a, b, u):
    return (a[0] + u*(b[0]-a[0]), slerp(a[1], b[1], u))


def smooth(u):
    return u*u*u*(10 + u*(-15 + 6*u))


def duration(a, b, speed, omega, rate):
    d, theta = errors(a, b)
    return max(1.875*d/speed, 1.875*theta/omega, 2/rate)


def path_summary(rows, low, high):
    p = np.array([r[2][0] for r in rows])
    q = np.array([r[3] for r in rows])
    return (np.linalg.norm(np.diff(p, axis=0), axis=1).sum(), p.min(axis=0), p.max(axis=0),
            np.minimum(q-low, high-q).min(), np.abs(np.diff(q, axis=0)).max())


def write_preview(path, rows):
    with open(path, 'w', encoding='utf-8', newline='') as f:
        w = csv.writer(f)
        w.writerow(['index','distance_m','base_x_m','base_y_m','base_z_m','base_qx','base_qy','base_qz','base_qw'])
        for i, d, pose, _ in rows:
            w.writerow([i, d, *pose[0], *pose[1]])


class Runner:
    def __init__(self):
        import rospy
        import actionlib
        import rosgraph
        import tf2_ros
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import JointState
        from controller_manager_msgs.srv import ListControllers, SwitchController, SwitchControllerRequest
        from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
        from trajectory_msgs.msg import JointTrajectoryPoint
        self.r = rospy
        self.PoseStamped = PoseStamped
        self.Goal = FollowJointTrajectoryGoal
        self.Point = JointTrajectoryPoint
        self.SwitchRequest = SwitchControllerRequest
        self.actionlib = actionlib
        self.Action = FollowJointTrajectoryAction
        self.master = rosgraph.Master(rospy.get_name())
        self.get = rospy.get_param
        self.mode = self.get('~mode')
        require(self.mode in ('initial', 'csv'), 'Invalid mode')
        self.execute = self.get('~execute', False)
        self.joints = self.get('~joint_names')
        self.qgoal = named_start_pose(self.joints, self.get('~joint_pose'))
        self.low = vec(self.get('~joint_lower'), 7)
        self.high = vec(self.get('~joint_upper'), 7)
        self.margin = self.positive('joint_margin')
        require(np.all(self.high > self.low + 2*self.margin), 'Invalid joint limits/margin')
        self.fjt = self.get('~joint_controller')
        self.motion = self.get('~motion_controller')
        self.handle = self.get('~handle_controller')
        require(len({self.fjt, self.motion, self.handle}) == 3, 'Controller names must be distinct')
        self.manager = rospy.resolve_name(self.get('~controller_manager')).rstrip('/')
        self.controller_ns = rospy.resolve_name(self.get('~controller_namespace')).rstrip('/')
        self.base = self.get('~base_frame')
        self.ee = self.get('~ee_frame')
        self.target = rospy.resolve_name(self.get('~target_topic'))
        self.joint_topic = rospy.resolve_name('~joint_states')
        self.rate = self.positive('publish_rate')
        self.dt = 1/self.rate
        self.stale = self.positive('state_timeout')
        self.move_speed = self.positive('max_dq')
        require(self.move_speed <= 0.05, 'max_dq exceeds trial limit 0.05 rad/s')
        self.acc = self.positive('max_joint_acceleration')
        self.speed = self.positive('path_speed')
        self.omega = self.positive('angular_speed')
        self.approach_speed = self.positive('approach_speed')
        self.max_actual_speed = self.positive('max_actual_joint_speed')
        self.pos_tol = self.positive('tracking_position_limit')
        self.rot_tol = self.positive('tracking_angle_limit')
        self.settle_tol = self.positive('settle_position_tolerance')
        self.settle_rot = self.positive('settle_angle_tolerance')
        self.settle_speed = self.positive('settle_joint_velocity')
        self.settle_time = self.positive('settle_duration')
        self.settle_timeout = self.positive('settle_timeout')
        self.max_joint_error = self.positive('initial_joint_tolerance')
        require(self.settle_tol < self.pos_tol and self.settle_rot < self.rot_tol, 'Settle tolerances must be smaller than tracking limits')
        self.check_q(self.qgoal, self.margin)
        rospy.loginfo('Start pose (%s): %s; min nominal margin %.4f rad; max_dq %.3f rad/s', self.joints, self.qgoal, np.minimum(self.qgoal-self.low, self.high-self.qgoal).min(), self.move_speed)
        self.rows = []
        self.approach_rows = []
        if self.mode == 'csv':
            source_urdf = self.get('~source_urdf', '')
            if not source_urdf and not self.execute:
                rospy.logwarn('PREVIEW: using display Xacro; equivalence to optimizer URDF is not verified.')
            t, q = resolve_source_transform(source_urdf, self.get('~source_urdf_xml', ''),
                                               self.get('~source_world_frame'), self.get('~source_base_frame'),
                                               self.execute)
            offset = float(self.get('~world_z_offset'))
            require(math.isfinite(offset), 'Invalid world_z_offset')
            self.rows = read_path(self.get('~csv_path'), t, q, offset, self.positive('max_csv_step'), self.positive('max_csv_angle_step'))
            s = path_summary(self.rows, self.low, self.high)
            rospy.loginfo('SOURCE world<-base t=%s quaternion=%s; world Z offset=%.4f m', t, q, offset)
            rospy.loginfo('CSV %d points; length %.4f m; base XYZ min=%s max=%s; reference q minimum margin %.4f rad, largest adjacent dq %.4f rad', len(self.rows), *s)
            rospy.loginfo('First base pose %s; last base pose %s', self.rows[0][2], self.rows[-1][2])
            if self.get('~preview_output', ''):
                write_preview(self.get('~preview_output'), self.rows)
            require(s[3] >= self.positive('min_reference_joint_margin'), 'Source IK is too close to joint limit; re-optimize source trajectory')
            require(s[4] <= self.positive('max_reference_joint_step'), 'Source IK branch jump: inspect optimized trajectory')
            approach = self.get('~approach_csv', '')
            if approach:
                approach_offset = float(self.get('~approach_world_z_offset', 0.0))
                require(math.isfinite(approach_offset), 'Invalid approach_world_z_offset')
                self.approach_rows = read_path(approach, t, q, approach_offset,
                                               self.positive('max_csv_step'), self.positive('max_csv_angle_step'))
                a = path_summary(self.approach_rows, self.low, self.high)
                require(a[3] >= self.positive('min_reference_joint_margin') and a[4] <= self.positive('max_reference_joint_step'),
                        'Approach reference IK margin/jump failed')
                dp, da = errors(self.approach_rows[-1][2], self.rows[0][2])
                require(dp <= self.positive('max_csv_step') and da <= self.positive('max_csv_angle_step'),
                        'Approach end is not close to path start')
                rospy.loginfo('Approach CSV %d points; length %.4f m; join gap %.4f m / %.4f rad', len(self.approach_rows), a[0], dp, da)

        self.pub = None
        self.client = None
        self.goal_sent = False
        self.owns_motion = False
        self.last_target = None
        self.next_health = 0
        self.lock = threading.Lock()
        self.js = None
        if not self.execute:
            rospy.loginfo('PREVIEW ONLY: no controller service, action or command publisher is created.')
            return
        require(self.get('~confirm_workspace', False), 'Execution needs confirm_workspace:=true after physical clearance check')
        if self.mode == 'csv':
            require(self.get('~confirm_frames', False), 'Execution needs confirm_frames:=true after physical registration/TCP check')
        # Intersect nominal limits with live URDF joint limits before any command.
        root = ET.fromstring(self.get(self.get('~robot_description_param')))
        joint_map = {j.get('name'): j for j in root.findall('joint')}
        for i, name in enumerate(self.joints):
            require(name in joint_map and joint_map[name].find('limit') is not None, 'Live URDF joint limit missing: ' + name)
            limit = joint_map[name].find('limit')
            self.low[i] = max(self.low[i], float(limit.get('lower')))
            self.high[i] = min(self.high[i], float(limit.get('upper')))
        self.check_q(self.qgoal, self.margin)
        for rows in (self.rows, self.approach_rows):
            for row in rows:
                self.check_q(row[3], self.positive('min_reference_joint_margin'))
        self.sub = rospy.Subscriber(self.joint_topic, JointState, self.joint_cb, queue_size=1, tcp_nodelay=True)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        for service in ('list_controllers', 'switch_controller'):
            rospy.wait_for_service(self.manager + '/' + service, timeout=10)
        self.list_srv = rospy.ServiceProxy(self.manager + '/list_controllers', ListControllers)
        self.switch_srv = rospy.ServiceProxy(self.manager + '/switch_controller', SwitchController)
        self.wait_state()

    def positive(self, name):
        x = float(self.get('~' + name))
        require(math.isfinite(x) and x > 0, 'Invalid positive parameter: ' + name)
        return x

    def joint_cb(self, msg):
        with self.lock:
            self.js = (msg, time.monotonic())

    def state(self):
        with self.lock:
            s = self.js
        require(s is not None and time.monotonic()-s[1] <= self.stale, 'JointState missing or stale')
        msg = s[0]
        age = (self.r.Time.now()-msg.header.stamp).to_sec()
        require(msg.header.stamp.to_sec() > 0 and -.05 <= age <= self.stale, 'JointState timestamp invalid/stale')
        ids = [msg.name.index(n) for n in self.joints]
        return vec([msg.position[i] for i in ids], 7), vec([msg.velocity[i] for i in ids], 7)

    def wait_state(self):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and not self.r.is_shutdown():
            try:
                self.state()
                return
            except (GuardError, ValueError, IndexError):
                time.sleep(.05)
        raise GuardError('No fresh complete JointState on ' + self.joint_topic)

    def check_q(self, q, margin):
        require(np.all(q-self.low >= margin) and np.all(self.high-q >= margin),
                'Joint limit guard: q=%s, minimum clearance=%g rad' % (q, np.minimum(q-self.low, self.high-q).min()))

    def controllers(self):
        return {c.name: c for c in self.list_srv().controller}

    def verify(self, expected, states=None):
        cs = self.controllers() if states is None else states
        require(expected in cs and cs[expected].state == 'running', expected + ' not running')
        self.check_conflicts(expected, cs)
        return cs

    def check_conflicts(self, expected, cs):
        for n in (self.fjt, self.motion, self.handle):
            if n != expected and n in cs:
                require(cs[n].state != 'running', 'Conflicting controller running: ' + n)
        for n,c in cs.items():
            if n != expected and c.state == 'running':
                for claim in c.claimed_resources:
                    # Read-only state interface may legitimately claim names.
                    if 'StateInterface' not in claim.hardware_interface:
                        require(not set(claim.resources).intersection(self.joints), 'Joint resource conflict: ' + n)

    def prepare_joint_controller(self):
        # Never stop a running controller implicitly. Start FJT only from idle.
        cs = self.controllers()
        require(self.fjt in cs, self.fjt + ' not loaded; start persistent bringup first')
        prefix = self.controller_ns + '/' + self.fjt + '/'
        require(self.get(prefix+'type') == 'position_controllers/JointTrajectoryController',
                'Unexpected FJT controller type')
        require(self.get(prefix+'joints') == self.joints, 'FJT configured joints mismatch')
        self.check_conflicts(self.fjt, cs)
        q, dq = self.state()
        self.check_q(q, 0.)
        require(np.max(np.abs(dq)) <= self.settle_speed, 'Robot not stationary before FJT activation')
        if cs[self.fjt].state == 'running':
            self.verify(self.fjt, cs)
            return
        require(cs[self.fjt].state in ('initialized','stopped'), 'FJT not ready to start')
        req = self.SwitchRequest()
        req.start_controllers = [self.fjt]
        req.stop_controllers = []
        req.strictness = self.SwitchRequest.STRICT
        req.start_asap = False
        req.timeout = 5.0
        require(self.switch_srv(req).ok, 'STRICT FJT start failed; inspect controller states')
        self.verify(self.fjt)
        q2, dq2 = self.state()
        require(np.max(np.abs(q2-q)) <= .002 and np.max(np.abs(dq2)) <= self.settle_speed,
                'Unexpected movement during FJT activation')
        self.r.loginfo('FJT started; persistent bringup owns controller lifetime')

    def publisher_guard(self, expect_own=False):
        pubs, subs, _ = self.master.getSystemState()
        others = set(dict(pubs).get(self.target, [])) - {self.r.get_name()}
        require(not others, 'Another target publisher exists: ' + str(others))
        if expect_own:
            require(self.pub is not None and self.pub.get_num_connections() > 0, 'No target subscriber connected')
            require(bool(dict(subs).get(self.target, [])), 'No target subscriber registered')

    def verify_motion_config(self):
        prefix = self.controller_ns + '/' + self.motion + '/'
        require(self.get(prefix+'robot_base_link') == self.base, 'FZI robot_base_link mismatch')
        require(self.get(prefix+'end_effector_link') == self.ee, 'FZI end_effector_link mismatch')
        require(self.get(prefix+'joints') == self.joints, 'FZI joints mismatch')
        topic = self.get(prefix+'target_frame_topic', 'target_frame')
        resolved = topic if topic.startswith('/') else prefix + topic
        require(resolved == self.target, 'FZI configured target topic mismatch (remap must be checked manually)')

    def pose(self):
        tf = self.buffer.lookup_transform(self.base, self.ee, self.r.Time(0), self.r.Duration(.05))
        age = (self.r.Time.now() - tf.header.stamp).to_sec()
        require(tf.header.stamp.to_sec() > 0 and -.05 <= age <= self.stale, 'TF stale or static: base->EE')
        v, q = tf.transform.translation, tf.transform.rotation
        return vec([v.x,v.y,v.z],3), unit([q.x,q.y,q.z,q.w])

    def check_shutdown(self):
        require(not self.r.is_shutdown(), 'ROS shutdown')

    def move_initial(self):
        from actionlib_msgs.msg import GoalStatus
        self.verify(self.fjt)
        q, dq = self.state()
        # Previous measured initial state can be close to the physical limit.
        # Permit only monotone retreat toward the interior during this FJT.
        self.check_q(q, 0.)
        require(np.max(np.abs(dq)) <= self.settle_speed, 'Robot must be stationary before FJT')
        floor = np.minimum(np.minimum(q-self.low, self.high-q), self.margin) - .002
        action = self.r.resolve_name('~follow_joint_trajectory')
        require(action == self.controller_ns + '/' + self.fjt + '/follow_joint_trajectory',
                'FJT action remap and configured controller disagree')
        self.client = self.actionlib.SimpleActionClient(action, self.Action)
        require(self.client.wait_for_server(self.r.Duration(10)), 'FJT action unavailable: ' + action)
        self.verify(self.fjt)
        q2, dq2 = self.state()
        # require(np.max(np.abs(q2-q)) <= .002 and np.max(np.abs(dq2)) <= self.settle_speed, 'Robot moved before FJT send')
        d = float(np.max(np.abs(self.qgoal-q2)))
        T = max(3., 1.875*d/self.move_speed, math.sqrt(5.774*d/self.acc))
        g = self.Goal()
        g.trajectory.joint_names = self.joints
        for position, stamp in ((q2, .1), (self.qgoal, T+.1)):
            p = self.Point()
            p.positions = position.tolist()
            p.velocities = [0.]*7
            p.accelerations = [0.]*7
            p.time_from_start = self.r.Duration(stamp)
            g.trajectory.points.append(p)
        g.goal_time_tolerance = self.r.Duration(2.)
        self.r.loginfo('FJT initial movement %.2f s; controller remains running afterwards', T)
        self.client.send_goal(g)
        self.goal_sent = True
        deadline = time.monotonic()+T+8
        next_check = 0
        while not self.client.wait_for_result(self.r.Duration(.05)):
            self.check_shutdown()
            require(time.monotonic() < deadline, 'FJT timeout')
            q, dq = self.state()
            self.check_q(q, 0.)
            require(np.all(np.minimum(q-self.low, self.high-q) >= floor), 'Joint moved closer to limit during FJT')
            require(np.max(np.abs(dq)) <= self.max_actual_speed, 'Joint speed guard during FJT')
            if time.monotonic() >= next_check:
                self.verify(self.fjt)
                next_check = time.monotonic()+.5
        result = self.client.get_result()
        self.goal_sent = False
        require(self.client.get_state() == GoalStatus.SUCCEEDED and result is not None and result.error_code == 0,
                'FJT action failed: ' + str(result))
        deadline = time.monotonic()+self.settle_timeout
        good = None
        while time.monotonic() < deadline:
            self.check_shutdown()
            self.verify(self.fjt)
            q, dq = self.state()
            self.check_q(q, self.margin)
            ok = np.max(np.abs(q-self.qgoal)) <= self.max_joint_error and np.max(np.abs(dq)) <= self.settle_speed
            good = (time.monotonic() if good is None else good) if ok else None
            if good is not None and time.monotonic()-good >= self.settle_time:
                self.r.loginfo('Initial pose settled; %s still running', self.fjt)
                return
            time.sleep(.05)
        raise GuardError('Initial joint position/velocity did not settle')

    def start_motion(self):
        self.verify_motion_config()
        cs = self.verify(self.fjt)
        require(self.motion in cs and cs[self.motion].state in ('initialized','stopped'), 'FZI must already be loaded and stopped')
        self.publisher_guard()
        q,dq = self.state()
        self.check_q(q,self.margin)
        require(np.max(np.abs(dq)) <= self.settle_speed, 'Robot not stationary for switch')
        current = self.pose()
        first = (self.approach_rows or self.rows)[0][2]
        dp, da = errors(current, first)
        self.r.loginfo('Approach gap: %.4f m, %.4f rad', dp, da)
        require(dp <= self.positive('max_approach_distance') and da <= self.positive('max_approach_angle'),
                'First point is too far away: review coordinate registration and use a separately validated approach')
        req = self.SwitchRequest()
        req.start_controllers = [self.motion]
        req.stop_controllers = [self.fjt]
        req.strictness = self.SwitchRequest.STRICT
        req.start_asap = False
        req.timeout = 5.0
        require(self.switch_srv(req).ok, 'STRICT controller switch failed; inspect controllers before recovery')
        self.owns_motion = True
        self.verify(self.motion)
        self.pub = self.r.Publisher(self.target, self.PoseStamped, queue_size=1, latch=False, tcp_nodelay=True)
        deadline = time.monotonic()+3
        while not self.pub.get_num_connections():
            self.check_shutdown()
            require(time.monotonic()<deadline, 'FZI target subscriber did not connect')
            time.sleep(.05)
        self.publisher_guard(True)
        now = self.pose()
        dp, da = errors(now,current)
        require(dp <= self.settle_tol and da <= self.settle_rot, 'Pose changed unexpectedly at switch')
        self.health(now)
        self.publish(now)
        return now

    def health(self, target=None):
        self.check_shutdown()
        q,dq = self.state()
        self.check_q(q,self.margin)
        require(np.max(np.abs(dq)) <= self.max_actual_speed, 'Actual joint velocity guard')
        if time.monotonic() >= self.next_health:
            self.verify(self.motion)
            self.publisher_guard(True)
            self.next_health = time.monotonic()+.25
        actual = self.pose()
        if target is not None:
            dp, da = errors(actual,target)
            require(dp <= self.pos_tol and da <= self.rot_tol, 'Tracking error %.4f m, %.4f rad' % (dp, da))
        return actual,dq

    def publish(self, pose):
        msg = self.PoseStamped()
        msg.header.stamp = self.r.Time.now()
        msg.header.frame_id = self.base
        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z = map(float,pose[0])
        msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w = map(float,pose[1])
        self.pub.publish(msg)
        self.last_target = pose

    def segment(self, a, b, speed):
        T = duration(a,b,speed,self.omega,self.rate)
        N = int(math.ceil(T*self.rate))
        # Per-segment quintic, fixed step time; no catch-up jumps after delays.
        for k in range(1,N+1):
            begin = time.monotonic()
            self.health(self.last_target)
            target = interpolate(a,b,smooth(k/N))
            self.publish(target)
            elapsed = time.monotonic()-begin
            time.sleep(max(0., self.dt-elapsed))

    def settle(self, target):
        good = None
        deadline = time.monotonic()+self.settle_timeout
        while time.monotonic() < deadline:
            actual,dq = self.health(target)
            dp,da = errors(actual,target)
            ok = dp <= self.settle_tol and da <= self.settle_rot and np.max(np.abs(dq)) <= self.settle_speed
            good = (time.monotonic() if good is None else good) if ok else None
            self.publish(target)
            if good is not None and time.monotonic()-good >= self.settle_time:
                return
            time.sleep(self.dt)
        raise GuardError('Target failed to settle')

    def play(self):
        current = self.start_motion()
        self.settle(current)
        self.r.loginfo('Approach first waypoint (not collision planned)')
        for row in self.approach_rows:
            self.segment(current,row[2],self.approach_speed)
            current = row[2]
        self.segment(current,self.rows[0][2],self.approach_speed)
        self.settle(self.rows[0][2])
        for prev,row in zip(self.rows,self.rows[1:]):
            self.segment(prev[2],row[2],self.speed)
            self.r.loginfo('CSV index %d/%d commanded',row[0],self.rows[-1][0])
        self.settle(self.rows[-1][2])
        self.r.loginfo('Trajectory complete. FZI remains running at final target. No automatic controller switch.')
        self.owns_motion = False  # normal completion, do not override final pose

    def abort(self):
        if self.goal_sent and self.client is not None:
            try:
                self.client.cancel_goal()
            except Exception as e:
                self.r.logerr('FJT cancel failed: %s',e)
        if self.owns_motion and self.pub is not None and not self.r.is_shutdown():
            # Best effort only. Never replace another publisher's command or use stale feedback.
            try:
                self.verify(self.motion)
                self.publisher_guard(True)
                self.state()
                hold = self.pose()
                for _ in range(5):
                    self.publish(hold)
                    time.sleep(self.dt)
                self.r.logwarn('Attempted hold at measured pose. Verify physically.')
            except Exception as e:
                self.r.logerr('Could not command hold: %s',e)
        self.r.logerr('No automatic recovery/switch. Use approved robot stop procedure if needed.')

    def run(self):
        if not self.execute:
            return
        move_initial = self.mode == 'initial' or self.get('~move_to_initial', True)
        if self.mode == 'csv':
            self.verify_motion_config()
            cs = self.controllers()
            require(self.motion in cs and cs[self.motion].state in ('initialized','stopped'), 'FZI must already be loaded and stopped')
            self.publisher_guard()
        if move_initial:
            self.prepare_joint_controller()
            self.move_initial()
        else:
            self.verify(self.fjt)
        if self.mode == 'csv':
            self.play()


def main():
    import rospy
    rospy.init_node('fzi_csv_trajectory')
    runner = None
    try:
        runner = Runner()
        runner.run()
    except (Exception, KeyboardInterrupt) as exc:
        rospy.logerr('Execution aborted: %s', exc)
        if runner is not None and runner.execute:
            runner.abort()
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())

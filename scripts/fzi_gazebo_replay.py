#!/usr/bin/env python3
"""Gazebo-only entrypoint for the existing FZI replay. No real bringup."""
import os
import csv
import math
import tempfile
import sys
import importlib.util
import time
import numpy as np
from urllib.parse import urlparse


def verify_gazebo(master_uri, sim_time, services, nodes):
    uri = urlparse(master_uri)
    if uri.scheme != 'http' or uri.hostname != '127.0.0.1' or uri.port != 11321:
        raise RuntimeError('Use isolated simulation master http://127.0.0.1:11321')
    if sim_time is not True:
        raise RuntimeError('Gazebo simulated time required')
    if any('franka_control' in n.split('/') for n in nodes):
        raise RuntimeError('Physical franka_control node detected; refusing playback')
    for service in ('/gazebo/get_world_properties', '/gazebo/get_model_state',
                    '/controller_manager/list_controllers',
                    '/controller_manager/switch_controller'):
        if set(services.get(service, [])) != {'/gazebo'}:
            raise RuntimeError('Expected Gazebo-only service owner: ' + service)



def approach_samples(module, start, targets, speed, omega, rate):
    """Nominal samples using exactly the existing Runner.segment time law.

    Row zero is the starting pose, not a new motion command. The nominal
    time uses the configured wall-clock step; it is not a measured timestamp.
    """
    index = 0
    yield index, 0, 0.0, start
    a = start
    for segment, b in enumerate(targets, 1):
        T = module.duration(a, b, speed, omega, rate)
        N = int(math.ceil(T * rate))
        for k in range(1, N + 1):
            index += 1
            yield index, segment, index / rate, module.interpolate(a, b, module.smooth(k / N))
        a = b


def write_approach_csv(path, module, start, targets, speed, omega, rate, frame, stamp):
    """Atomically replace the export, never send any ROS commands."""
    path = os.path.abspath(os.path.expanduser(path))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    temporary = None
    count = 0
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', newline='',
                                         dir=os.path.dirname(path), delete=False) as stream:
            temporary = stream.name
            writer = csv.writer(stream)
            writer.writerow(['index', 'segment', 'time_from_start_s', 'frame_id',
                             'start_tf_stamp_s', 'base_x_m', 'base_y_m', 'base_z_m',
                             'base_qx', 'base_qy', 'base_qz', 'base_qw'])
            for i, seg, t, pose in approach_samples(module, start, targets, speed, omega, rate):
                writer.writerow([i, seg, '%.9f' % t, frame, '%.9f' % stamp,
                                 *('%.12f' % float(v) for v in (*pose[0], *pose[1]))])
                count += 1
        os.replace(temporary, path)
        temporary = None
    finally:
        if temporary is not None:
            os.unlink(temporary)
    return count


def read_export_start(runner, module):
    """Read live Gazebo TF even in preview, with a wall-clock timeout."""
    import tf2_ros
    if hasattr(runner, 'buffer'):
        buffer = runner.buffer
        listener = runner.listener
    else:
        buffer = tf2_ros.Buffer()
        listener = tf2_ros.TransformListener(buffer)
    deadline = time.monotonic() + 10.0
    last_error = 'No transform received'
    while time.monotonic() < deadline and not runner.r.is_shutdown():
        try:
            tf = buffer.lookup_transform(runner.base, runner.ee, runner.r.Time(0))
            age = (runner.r.Time.now() - tf.header.stamp).to_sec()
            module.require(tf.header.stamp.to_sec() > 0 and -.05 <= age <= runner.stale,
                           'TF stale or static: base->EE')
            p, q = tf.transform.translation, tf.transform.rotation
            return (module.vec([p.x, p.y, p.z], 3), module.unit([q.x, q.y, q.z, q.w])), tf.header.stamp.to_sec()
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException, module.GuardError) as exc:
            last_error = str(exc)
            time.sleep(.05)
    raise RuntimeError('Cannot export approach: no fresh Gazebo TF: ' + last_error)


def export_approach(runner, module, assert_isolated):
    path = runner.get('~approach_output', '')
    if not path:
        return
    assert_isolated()
    output = os.path.realpath(os.path.expanduser(path))
    for key in ('csv_path', 'source_urdf', 'approach_csv'):
        source = runner.get('~' + key, '')
        if source and output == os.path.realpath(os.path.expanduser(source)):
            raise RuntimeError('approach_output must not overwrite input: ' + key)
    start, stamp = read_export_start(runner, module)
    targets = [row[2] for row in runner.approach_rows] + [runner.rows[0][2]]
    count = write_approach_csv(path, module, start, targets, runner.approach_speed,
                               runner.omega, runner.rate, runner.base, stamp)
    dp, da = module.errors(start, targets[-1])
    runner.r.loginfo('GAZEBO approach preview start (before switch): XYZ=%s quat=%s TF stamp=%.6f',
                     start[0], start[1], stamp)
    runner.r.loginfo('GAZEBO approach preview goal: XYZ=%s quat=%s; direct gap %.6f m / %.6f rad',
                     targets[-1][0], targets[-1][1], dp, da)
    runner.r.loginfo('GAZEBO approach preview exported: %s; %d rows including start; nominal %.3f s; %.1f Hz',
                     os.path.abspath(os.path.expanduser(path)), count, (count - 1) / runner.rate, runner.rate)
    runner.r.logwarn('Approach CSV is a pre-switch geometric plan, not actual commands, IK or collision validation.')


def simulation_runner_class(module, assert_isolated, enforce):
    """Only constructed by the isolated Gazebo entrypoint. No real Runner changes."""
    if not isinstance(enforce, bool):
        raise ValueError('enforce_motion_thresholds must be a boolean')
    assert_isolated()

    class SimulationRunner(module.Runner):
        def __init__(self):
            self.warning_times = {}
            super().__init__()
            module.require(self.mode == 'csv' and not self.get('~move_to_initial', True),
                           'Gazebo replay requires CSV mode without FJT initial movement')

        def motion_check(self, ok, key, detail):
            if ok:
                return
            now = time.monotonic()
            if now - self.warning_times.get(key, float('-inf')) >= 2.0:
                self.r.logwarn('GAZEBO threshold exceeded (continuing): %s', detail)
                self.warning_times[key] = now

        def start_motion(self):
            assert_isolated()
            if enforce:
                return super().start_motion()
            self.verify_motion_config()
            cs = self.verify(self.fjt)
            module.require(self.motion in cs and cs[self.motion].state in ('initialized', 'stopped'),
                           'FZI must already be loaded and stopped')
            self.publisher_guard()
            q, dq = self.state()
            self.check_q(q, 0.)  # actual URDF joint limits, not the optional margin
            self.motion_check(np.all(q-self.low >= self.margin) and np.all(self.high-q >= self.margin),
                              'switch_margin', 'Joint margin before switch: %.6f rad (limit %.6f)' %
                              (np.minimum(q-self.low, self.high-q).min(), self.margin))
            vmax = float(np.max(np.abs(dq)))
            self.motion_check(vmax <= self.settle_speed, 'switch_velocity',
                              'Joint speed before switch: %.6f rad/s (limit %.6f)' % (vmax, self.settle_speed))
            current = self.pose()
            first = (self.approach_rows or self.rows)[0][2]
            dp, da = module.errors(current, first)
            self.r.loginfo('Approach gap: %.4f m, %.4f rad', dp, da)
            self.motion_check(dp <= self.positive('max_approach_distance') and da <= self.positive('max_approach_angle'),
                              'approach', 'Approach gap: %.6f m / %.6f rad' % (dp, da))
            req = self.SwitchRequest()
            req.start_controllers = [self.motion]
            req.stop_controllers = [self.fjt]
            req.strictness = self.SwitchRequest.STRICT
            req.start_asap = False
            req.timeout = 5.0
            assert_isolated()
            module.require(self.switch_srv(req).ok, 'STRICT controller switch failed')
            self.owns_motion = True
            self.verify(self.motion)
            self.pub = self.r.Publisher(self.target, self.PoseStamped, queue_size=1, latch=False, tcp_nodelay=True)
            deadline = time.monotonic()+3
            while not self.pub.get_num_connections():
                self.check_shutdown()
                module.require(time.monotonic() < deadline, 'FZI target subscriber did not connect')
                time.sleep(.05)
            self.publisher_guard(True)
            now = self.pose()
            dp, da = module.errors(now, current)
            self.r.loginfo('GAZEBO switch measured: %.6f m, %.6f rad', dp, da)
            self.motion_check(dp <= self.settle_tol and da <= self.settle_rot, 'switch_pose',
                              'Pose changed unexpectedly at switch: %.6f m / %.6f rad (limits %.6f / %.6f)' %
                              (dp, da, self.settle_tol, self.settle_rot))
            self.health(now)
            self.publish(now)
            return now

        def health(self, target=None):
            if enforce:
                return super().health(target)
            self.check_shutdown()
            q, dq = self.state()
            self.check_q(q, 0.)
            margin = float(np.minimum(q-self.low, self.high-q).min())
            vmax = float(np.max(np.abs(dq)))
            self.motion_check(margin >= self.margin, 'joint_margin',
                              'Joint margin %.6f rad (limit %.6f)' % (margin, self.margin))
            self.motion_check(vmax <= self.max_actual_speed, 'joint_speed',
                              'Actual joint speed %.6f rad/s (limit %.6f)' % (vmax, self.max_actual_speed))
            if time.monotonic() >= self.next_health:
                assert_isolated()
                self.verify(self.motion)
                self.publisher_guard(True)
                self.next_health = time.monotonic()+.25
            actual = self.pose()
            if target is not None:
                dp, da = module.errors(actual, target)
                self.motion_check(dp <= self.pos_tol and da <= self.rot_tol, 'tracking',
                                  'Tracking error %.6f m / %.6f rad (limits %.6f / %.6f)' %
                                  (dp, da, self.pos_tol, self.rot_tol))
            return actual, dq

        def settle(self, target):
            if enforce:
                return super().settle(target)
            # Fixed-duration hold instead of waiting for convergence; log residuals.
            deadline = time.monotonic()+self.settle_time
            while True:
                actual, dq = self.health(target)
                self.publish(target)
                if time.monotonic() >= deadline:
                    break
                time.sleep(min(self.dt, max(0., deadline-time.monotonic())))
            dp, da = module.errors(actual, target)
            vmax = float(np.max(np.abs(dq)))
            self.r.loginfo('GAZEBO hold residual: %.6f m / %.6f rad; max dq %.6f rad/s', dp, da, vmax)
            self.motion_check(dp <= self.settle_tol and da <= self.settle_rot and vmax <= self.settle_speed,
                              'settle', 'Target did not settle: %.6f m / %.6f rad / %.6f rad/s' % (dp, da, vmax))

    return SimulationRunner


def main():
    import rospy
    import rosgraph
    import rospkg
    from gazebo_msgs.srv import GetModelState
    rospy.init_node('fzi_gazebo_replay')
    runner = None
    try:
        master = rosgraph.Master(rospy.get_name())
        def assert_isolated():
            pubs, subs, srvs = master.getSystemState()
            nodes = {n for _, owners in pubs + subs + srvs for n in owners}
            verify_gazebo(os.environ.get('ROS_MASTER_URI', ''),
                          rospy.get_param('/use_sim_time', False), dict(srvs), nodes)
            if set(dict(pubs).get('/clock', [])) != {'/gazebo'}:
                raise RuntimeError('Expected /clock from /gazebo only')
        assert_isolated()
        model = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)('panda', 'world')
        if not model.success:
            raise RuntimeError('Gazebo Panda model unavailable: ' + model.status_message)
        # Only this verified simulation entrypoint uses the larger test envelope.
        # Existing real-robot script, launch and YAML are not modified.
        rospy.set_param('~max_approach_distance', 0.20)
        rospy.set_param('~max_approach_angle', 1.70)
        rospy.set_param('~confirm_workspace', True)
        rospy.set_param('~confirm_frames', True)
        rospy.logwarn('GAZEBO ONLY: testing direct approach; no collision planning. No real-robot clearance implied.')
        filename = os.path.join(rospkg.RosPack().get_path('panda_fzi_motion'), 'scripts', 'fzi_csv_trajectory.py')
        spec = importlib.util.spec_from_file_location('fzi_replay_existing', filename)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        enforce = rospy.get_param('~enforce_motion_thresholds', True)
        rospy.logwarn('GAZEBO ONLY: enforce_motion_thresholds=%s; motion thresholds are %s',
                      enforce, 'fatal' if enforce else 'diagnostic only')
        runner = simulation_runner_class(module, assert_isolated, enforce)()
        export_approach(runner, module, assert_isolated)
        runner.run()
    except (Exception, KeyboardInterrupt) as exc:
        rospy.logerr('Gazebo replay aborted: %s', exc)
        if runner is not None and runner.execute:
            try:
                assert_isolated()
                runner.abort()
            except Exception as isolation_error:
                rospy.logerr('No hold command sent: Gazebo isolation check failed: %s', isolation_error)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())

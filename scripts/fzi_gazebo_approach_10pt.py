#!/usr/bin/env python3
"""Fixed-step, Gazebo-only replay of ten precomputed base-frame poses.
No IK, interpolation or arrival waiting. Never use this node with a real robot.
"""
import csv
import math
import os
import sys
import time
from urllib.parse import urlparse

FRAME = 'panda_link0'
TARGET = '/my_cartesian_motion_controller/target_frame'
FZI = 'my_cartesian_motion_controller'
FJT = 'position_joint_trajectory_controller'
MANAGER = '/controller_manager'
POSE_FIELDS = ('base_x_m', 'base_y_m', 'base_z_m', 'base_qx', 'base_qy', 'base_qz', 'base_qw')


def select_indices(n, count=10):
    if n < count or count < 2:
        raise ValueError('Need at least count rows and count >= 2')
    return [round(i * (n - 1) / (count - 1)) for i in range(count)]


def read_poses(path):
    with open(os.path.expanduser(path), newline='', encoding='utf-8-sig') as f:
        rows = list(csv.DictReader(f))
    if len(rows) < 10:
        raise ValueError('CSV must contain at least 10 rows')
    last_index = -1
    last_time = -1.0
    result = []
    for row in rows:
        index = int(row['index'])
        stamp = float(row['time_from_start_s'])
        if index <= last_index or not math.isfinite(stamp) or stamp <= last_time:
            raise ValueError('CSV indices and original times must increase strictly')
        if row['frame_id'] != FRAME:
            raise ValueError('Unexpected frame_id: ' + row['frame_id'])
        values = tuple(float(row[k]) for k in POSE_FIELDS)
        if not all(map(math.isfinite, values)):
            raise ValueError('Non-finite pose')
        norm = math.sqrt(sum(v*v for v in values[3:]))
        if not math.isclose(norm, 1.0, rel_tol=1e-5, abs_tol=1e-5):
            raise ValueError('Invalid quaternion norm at index %d' % index)
        result.append((index, stamp, values))
        last_index, last_time = index, stamp
    # A preselected ten-point file is used as-is; full files are reduced here.
    return [result[i] for i in select_indices(len(result))]


def verify_graph(uri, sim_time, graph, own_node=None):
    u = urlparse(uri)
    if (u.scheme, u.hostname, u.port) != ('http', '127.0.0.1', 11321):
        raise RuntimeError('Use isolated Gazebo master http://127.0.0.1:11321')
    if sim_time is not True:
        raise RuntimeError('Gazebo /use_sim_time=true required')
    pubs, subs, services = map(dict, graph)
    nodes = {n for entries in (pubs, subs, services) for owners in entries.values() for n in owners}
    if any('franka_control' in n.split('/') for n in nodes):
        raise RuntimeError('Physical franka_control node detected')
    for service in ('/gazebo/get_world_properties', '/gazebo/get_model_state',
                    MANAGER + '/list_controllers', MANAGER + '/switch_controller'):
        if set(services.get(service, [])) != {'/gazebo'}:
            raise RuntimeError('Expected Gazebo service owner: ' + service)
    if set(pubs.get('/clock', [])) != {'/gazebo'}:
        raise RuntimeError('Expected /clock from /gazebo only')
    if '/gazebo' not in subs.get(TARGET, []):
        raise RuntimeError('Gazebo must subscribe to ' + TARGET)
    actual = set(pubs.get(TARGET, []))
    expected = {own_node} if own_node else set()
    if actual != expected:
        raise RuntimeError('Unexpected target publisher(s): %s; expected %s' % (actual, expected))


def require_controller_state(controllers, before):
    by_name = {c.name: c for c in controllers}
    if FZI not in by_name or FJT not in by_name:
        raise RuntimeError('Both FZI and FJT controllers must be loaded')
    if by_name[FZI].type != 'position_controllers/CartesianMotionController':
        raise RuntimeError('Unexpected FZI controller type')
    if by_name[FJT].type != 'position_controllers/JointTrajectoryController':
        raise RuntimeError('Unexpected FJT controller type')
    expected_running = FJT if before else FZI
    expected_stopped = FZI if before else FJT
    if (by_name[expected_running].state != 'running' or
            by_name[expected_stopped].state not in ('initialized', 'stopped')):
        raise RuntimeError('Expected %s running and %s inactive; restart Gazebo for a repeatable test' %
                           (expected_running, expected_stopped))
    if 'my_motion_control_handle' in by_name:
        raise RuntimeError('MotionControlHandle must not be loaded for this test')
    joints = {'panda_joint%d' % i for i in range(1, 8)}
    for c in controllers:
        if c.name != expected_running and c.state == 'running':
            for resource in c.claimed_resources:
                # JointStateInterface is read-only; other interfaces are conservative.
                if 'JointStateInterface' not in resource.hardware_interface and joints.intersection(resource.resources):
                    raise RuntimeError('Conflicting active controller: ' + c.name)


def main():
    import rospy
    import rosgraph
    from geometry_msgs.msg import PoseStamped
    from controller_manager_msgs.srv import ListControllers, SwitchController, SwitchControllerRequest
    from gazebo_msgs.srv import GetModelState

    rospy.init_node('fzi_gazebo_approach_10pt')
    try:
        path = rospy.get_param('~csv_path')
        interval = float(rospy.get_param('~interval_s', 3.0))
        execute = rospy.get_param('~execute', False)
        if not math.isfinite(interval) or interval <= 0:
            raise ValueError('interval_s must be finite and positive')
        if not isinstance(execute, bool):
            raise ValueError('execute must be boolean')
        points = read_poses(path)
        for i, (index, original_t, pose) in enumerate(points):
            rospy.loginfo('step %02d/10 | source index %d | source %.3fs | publish %.3fs | XYZ=%s | quaternion=%s',
                          i+1, index, original_t, i*interval, pose[:3], pose[3:])
        if not execute:
            rospy.loginfo('PREVIEW ONLY: 10 points; no controller switch or target publication')
            return 0

        master = rosgraph.Master(rospy.get_name())
        def isolated(own=None):
            verify_graph(os.environ.get('ROS_MASTER_URI', ''),
                         rospy.get_param('/use_sim_time', False), master.getSystemState(), own)

        isolated()
        model = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)('panda', 'world')
        if not model.success:
            raise RuntimeError('Gazebo model panda unavailable: ' + model.status_message)
        if rospy.get_param('/'+FZI+'/robot_base_link') != FRAME or rospy.get_param('/'+FZI+'/end_effector_link') != 'panda_link8':
            raise RuntimeError('FZI base/EE frame mismatch')
        if rospy.get_param('/'+FZI+'/target_frame_topic') not in ('target_frame', TARGET):
            raise RuntimeError('FZI target topic mismatch')
        listing = rospy.ServiceProxy(MANAGER+'/list_controllers', ListControllers)
        require_controller_state(listing().controller, before=True)
        rospy.logwarn('GAZEBO ONLY: discrete targets, no arrival or tracking gating; switching transients are not fixed.')
        # Connect before switching; the first CSV pose is still sent only after STRICT switch.
        pub = rospy.Publisher(TARGET, PoseStamped, queue_size=1, latch=False, tcp_nodelay=True)
        deadline = time.monotonic()+5.0
        while not rospy.is_shutdown() and (pub.get_num_connections() == 0 or rospy.Time.now().to_sec() <= 0):
            if time.monotonic() >= deadline:
                raise RuntimeError('No subscriber connection or simulation time; check Gazebo')
            time.sleep(.02)
        if rospy.is_shutdown():
            return 1
        isolated(rospy.get_name())
        require_controller_state(listing().controller, before=True)
        req = SwitchControllerRequest()
        req.start_controllers = [FZI]
        req.stop_controllers = [FJT]
        req.strictness = SwitchControllerRequest.STRICT
        req.start_asap = False
        req.timeout = 5.0
        if not rospy.ServiceProxy(MANAGER+'/switch_controller', SwitchController)(req).ok:
            raise RuntimeError('STRICT switch failed')
        # No TF, joint or arrival threshold decides the time to advance.
        first_stamp = None
        for i, (index, original_t, pose) in enumerate(points):
            if rospy.is_shutdown():
                return 1
            isolated(rospy.get_name())
            require_controller_state(listing().controller, before=False)
            if pub.get_num_connections() == 0:
                raise RuntimeError('Target subscriber disconnected')
            msg = PoseStamped()
            msg.header.frame_id = FRAME
            msg.header.stamp = rospy.Time.now()
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pose[:3]
            msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = pose[3:]
            if first_stamp is None:
                first_stamp = msg.header.stamp
            pub.publish(msg)
            rospy.loginfo('PUBLISHED %02d/10 | source index %d | elapsed sim %.3fs | XYZ=%s | quat=%s',
                          i+1, index, (msg.header.stamp-first_stamp).to_sec(), pose[:3], pose[3:])
            rospy.sleep(interval)  # Gazebo simulation time; holds last target during the interval.
        rospy.loginfo('10 targets published; final %.3fs interval elapsed. Arrival NOT verified; FZI remains running.', interval)
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        rospy.logerr('Gazebo approach test aborted: %s. No automatic controller switch; inspect/restart simulation.', exc)
        return 1


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""Read-only real-state or static preview -> dual model and CSV markers."""
import csv
import math
import xml.etree.ElementTree as ET


def display_positions(urdf, panda2):
    """Build display-only defaults for independent movable joints."""
    root = ET.fromstring(urdf)
    result = {}
    if len(panda2) != 7 or not all(math.isfinite(v) for v in panda2):
        raise ValueError('panda2_positions must contain seven finite values')
    for joint in root.findall('joint'):
        if joint.get('type') not in ('revolute', 'continuous', 'prismatic') or joint.find('mimic') is not None:
            continue
        name = joint.get('name')
        value = 0.001 if 'finger_joint' in name else 0.0
        if name in ['panda_2_joint%d' % i for i in range(1, 8)]:
            value = panda2[int(name[-1])-1]
        limit = joint.find('limit')
        if joint.get('type') != 'continuous' and limit is not None:
            value = max(float(limit.get('lower', '-inf')), min(float(limit.get('upper', 'inf')), value))
        result[name] = value
    for arm in ('panda_1', 'panda_2'):
        if not all('%s_joint%d' % (arm, i) in result for i in range(1, 8)):
            raise ValueError('Dual URDF lacks expected seven independent joints for ' + arm)
    return result


def merge_positions(defaults, names, positions, arm_id='panda'):
    if len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError('Invalid JointState arrays')
    measured = dict(zip(names, positions))
    result = dict(defaults)
    for i in range(1, 8):
        name = '%s_joint%d' % (arm_id, i)
        if name not in measured or not math.isfinite(measured[name]):
            raise ValueError('Missing or invalid real joint: ' + name)
        result['panda_1_joint%d' % i] = measured[name]
    # Copy optional measured hand joints only if the visual model has a matching name.
    for name, value in measured.items():
        if name.startswith(arm_id + '_') and math.isfinite(value):
            visual_name = 'panda_1' + name[len(arm_id):]
            if visual_name in result:
                result[visual_name] = value
    return result


def read_world_path(filename, offset):
    """Read CSV file order, in optimizer world coordinates (meters)."""
    if not math.isfinite(offset):
        raise ValueError('world_z_offset must be finite')
    result = []
    previous = None
    with open(filename, encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames or not {'index', 'x', 'y', 'z'}.issubset(reader.fieldnames):
            raise ValueError('CSV visualization requires index,x,y,z columns')
        for row in reader:
            try:
                index = float(row['index'])
                xyz = tuple(float(row[k]) for k in ('x', 'y', 'z'))
            except (TypeError, ValueError) as exc:
                raise ValueError('Invalid CSV row %d' % reader.line_num) from exc
            if not math.isfinite(index) or not index.is_integer() or (previous is not None and index <= previous):
                raise ValueError('CSV indices must be increasing integers')
            point = (xyz[0], xyz[1], xyz[2] + offset)
            if not all(math.isfinite(v) for v in point):
                raise ValueError('Non-finite CSV point at row %d' % reader.line_num)
            result.append(point)
            previous = index
    if len(result) < 2:
        raise ValueError('CSV visualization requires at least two points')
    return result


def static_preview_positions(defaults, mapping, arm_id):
    names = ['%s_joint%d' % (arm_id, i) for i in range(1, 8)]
    if not isinstance(mapping, dict) or set(mapping) != set(names):
        raise ValueError('preview_pose/joint_pose must define seven Panda 1 joints')
    return merge_positions(defaults, names, [float(mapping[n]) for n in names], arm_id)


def make_path_markers(points, offset):
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker, MarkerArray
    import rospy

    def marker(mid, kind, color, scale):
        m = Marker()
        m.header.frame_id = 'world'
        m.header.stamp = rospy.Time(0)
        m.ns = 'optimized_csv'
        m.id = mid
        m.type = kind
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color.r, m.color.g, m.color.b, m.color.a = color
        return m

    line = marker(0, Marker.LINE_STRIP, (0.1, 0.75, 1.0, 1.0), (0.004, 0.0, 0.0))
    dots = marker(1, Marker.SPHERE_LIST, (1.0, 0.75, 0.1, 1.0), (0.012,)*3)
    line.points = [Point(*p) for p in points]
    dots.points = [Point(*p) for p in points]
    markers = [line, dots]
    for mid, pos, label, color in [(2, points[0], 'START', (0.1, 1.0, 0.2, 1.0)),
                                   (3, points[-1], 'END', (1.0, 0.2, 0.2, 1.0))]:
        m = marker(mid, Marker.SPHERE, color, (0.025,)*3)
        m.pose.position = Point(*pos)
        text = marker(mid+2, Marker.TEXT_VIEW_FACING, color, (0.0, 0.0, 0.025))
        text.pose.position = Point(pos[0], pos[1], pos[2]+0.035)
        text.text = label
        markers.extend([m, text])
    info = marker(6, Marker.TEXT_VIEW_FACING, (0.9, 0.9, 0.9, 1.0), (0.0, 0.0, 0.024))
    info.pose.position = Point(sum(p[0] for p in points)/len(points),
                               sum(p[1] for p in points)/len(points),
                               max(p[2] for p in points)+0.08)
    info.text = 'CSV: %d points | world Z offset %+.0f mm' % (len(points), offset*1000)
    markers.append(info)
    return MarkerArray(markers=markers)


def main():
    import rospy
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import PoseStamped
    rospy.init_node('joint_state_bridge')
    defaults = display_positions(rospy.get_param('/dual_display/robot_description'), rospy.get_param('~panda2_positions'))
    arm_id = rospy.get_param('~real_arm_id', 'panda')
    real_base = rospy.get_param('~real_base_frame', 'panda_link0')
    visual_base = rospy.get_param('~visual_base_frame', 'panda_1_link0')
    joint_pub = rospy.Publisher('/dual_display/joint_states', JointState, queue_size=1)
    display_only = rospy.get_param('~display_only', False)
    # Latched: RViz can connect after the first publication.
    marker_pub = None
    if rospy.get_param('~show_csv_path', True):
        from visualization_msgs.msg import MarkerArray
        try:
            offset = float(rospy.get_param('~world_z_offset', 0.05))
            filename = rospy.get_param('~csv_path')
            points = read_world_path(filename, offset)
            marker_pub = rospy.Publisher('/dual_display/optimized_trajectory', MarkerArray, queue_size=1, latch=True)
            marker_pub.publish(make_path_markers(points, offset))
            rospy.loginfo('CSV visualization: %d points; world Z offset %+.4f m; %s', len(points), offset, filename)
            rospy.logwarn('CSV visualization assumes optimizer world equals display world; no IK or collision validation.')
        except (OSError, ValueError, KeyError, TypeError) as exc:
            rospy.logerr('CSV visualization failed: %s', exc)
            # Keep the robot display available even when the optional CSV is invalid.

    if display_only:
        positions = static_preview_positions(defaults, rospy.get_param('~preview_pose/joint_pose'), arm_id)
        def publish_static(_event):
            out = JointState()
            out.header.stamp = rospy.Time.now()
            out.name = list(positions)
            out.position = list(positions.values())
            joint_pub.publish(out)
        publish_static(None)
        timer = rospy.Timer(rospy.Duration(0.1), publish_static)
        rospy.loginfo('DISPLAY ONLY: Panda 1 configured initial pose, Panda 2 fixed; no hardware subscribers or command publisher.')
        rospy.spin()
        timer.shutdown()
        return

    target_pub = rospy.Publisher('/dual_display/target_frame', PoseStamped, queue_size=1)

    def joint_callback(msg):
        try:
            merged = merge_positions(defaults, msg.name, msg.position, arm_id)
        except ValueError as exc:
            rospy.logwarn_throttle(5, str(exc))
            return
        out = JointState()
        out.header.stamp = msg.header.stamp if msg.header.stamp != rospy.Time(0) else rospy.Time.now()
        out.name = list(merged)
        out.position = list(merged.values())
        joint_pub.publish(out)

    def target_callback(msg):
        if msg.header.frame_id != real_base:
            rospy.logwarn_throttle(5, 'Display target ignored: unexpected base frame')
            return
        out = PoseStamped()
        out.header.stamp = rospy.Time(0)  # RViz uses latest visual TF
        out.header.frame_id = visual_base
        out.pose = msg.pose  # local coordinates assumed identical, display only
        target_pub.publish(out)

    subs = [rospy.Subscriber('~real_joint_states', JointState, joint_callback, queue_size=1),
            rospy.Subscriber('~real_target', PoseStamped, target_callback, queue_size=1)]
    rospy.loginfo('Dual RViz bridge: Panda 1 measured, Panda 2 display only; no command publisher.')
    rospy.spin()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Read-only real-state -> dual model visualization; never publishes commands."""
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

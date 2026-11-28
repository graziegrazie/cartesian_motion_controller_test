import rospy
import numpy as np
from franka_msgs.msg import FrankaState

TARGET_TOPIC_NAME = "/panda_dual/panda_1_state_controller/franka_states"

MAX_FORCE = 0
MIN_FORCE = 1000000

MAX_FX = 0
MIN_FX = 1000000

def callback(data):
    global MAX_FORCE, MIN_FORCE
    global MAX_FX, MIN_FX

    measured_wrench = data.K_F_ext_hat_K
    #rospy.loginfo("measured wrench: [%f, %f, %f, %f, %f, %f]" % (measured_wrench[0],measured_wrench[1],measured_wrench[2],measured_wrench[3],measured_wrench[4],measured_wrench[5],))
    
    measured_force = np.linalg.norm(measured_wrench[0:2])
    measured_fx    = measured_wrench[0]
    #print("force: %f" % (measured_force))

    if measured_force > MAX_FORCE:
        MAX_FORCE = measured_force
    else:
        pass

    if measured_force < MIN_FORCE:
        MIN_FORCE = measured_force
    else:
        pass

    if measured_fx > MAX_FX:
        MAX_FX = measured_fx
    else:
        pass

    if measured_fx < MIN_FX:
        MIN_FX = measured_fx
    else:
        pass
    print("MAX F %f, min F %f, MAX Fx %f, min Fx %f" % (MAX_FORCE, MIN_FORCE, MAX_FX, MIN_FX))

if __name__ == '__main__':
    try:
        rospy.init_node('franka_states_ext_force_visualizer')
        rospy.Subscriber(TARGET_TOPIC_NAME, FrankaState, callback)
    except rospy.ROSInterruptException:
        rospy.logerr('franka_states_ext_force_visualizer initialization failed')
    
    rospy.spin()
#!/usr/bin/env python3
# 这是一个简单的话题发布示例
import rospy
from std_msgs.msg import Float64

if __name__ == "__main__":
    dt1=Float64()
    dt2=Float64()
    pub1 = rospy.Publisher('/wheel_leg/joint1_position_controller/command' , Float64, queue_size=10)
    # pub2 = rospy.Publisher('/wheel_leg/joint2_position_controller/command' , Float64, queue_size=10)
    # pub3 = rospy.Publisher('/wheel_leg/joint3_position_controller/command' , Float64, queue_size=10)
    # pub4 = rospy.Publisher('/wheel_leg/joint4_position_controller/command' , Float64, queue_size=10)
    # pub5 = rospy.Publisher('/wheel_leg/joint5_position_controller/command' , Float64, queue_size=10)
    # pub6 = rospy.Publisher('/wheel_leg/joint6_position_controller/command' , Float64, queue_size=10)
    rospy.init_node('talker', anonymous=True)
    rate = rospy.Rate(100) # 20hz
    # 计算控制周期
    # dt2.data = rate.sleep_dur.to_sec()
    count1 =3.14 
    count2 =0  
    count3 =0
    count4 =0  
    count5 =0 
    count6 =0 
    
    while not rospy.is_shutdown():
        # count3+=0.5
        # count6+=0.5
        pub1.publish(count1)
        # pub2.publish(count2)
        # pub3.publish(count3)
        # pub4.publish(count4)
        # pub5.publish(count5)
        # pub6.publish(-count6)
        # rospy.loginfo("周期为: dt1=%f",dt2.data)
        rate.sleep()

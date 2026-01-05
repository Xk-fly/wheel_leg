#!/usr/bin/env python3
from control_msgs.msg import JointControllerState
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from sensor_msgs.msg import Imu
import rospy
import control
import math
import numpy as np


# # 机器人的参数
# m = 8.4775#等价质量
# M = 0.908 #轮子质量
# g = 9.8
# L = 0.2544 #等价摆长
wheel_radius=0.1




# # 状态空间方程中的A、B矩阵
# A = np.matrix([ [0                    , 1, 0, 0],
#                 [(3/2*M+m)*g/(3/2*M*L), 0, 0, 0],
#                 [0                    , 0, 0, 1],
#                 [-m*g/(3/2*M)         , 0, 0, 0]
#                 ])

# B = np.matrix([ [0],
#                 [(m*L/wheel_radius+m+3/2*M)/(3/2*M*m*L*L)],
#                 [0],
#                 [ -(1/L+1/wheel_radius)/(3/2*M)]
#                 ])
# # lqr控制所需的Q、R矩阵
# Q = np.diag( [2.5,2,0.5,1] ) # [3082500,1,1,10][300,100,1,100][4,2,1,2]
# R = np.diag( [2] )

# # 使用control库中的lqr函数来获取控制反馈增益K值
# K, S, E = control.lqr( A, B, Q, R )
# 计算出K
K = np.array([15.1210, 1.6435, -0.5, -1.3278])

class LQR_Controller:
    def __init__(self):
        rospy.init_node('LQR_Controller')
        self.rate = rospy.Rate(50) # 30hz
        # 初始化变量来存储左轮和右轮的速度和位置
        self.left_wheel_velocity = 0.0
        self.right_wheel_velocity = 0.0
        self.left_wheel_position = 0.0
        self.right_wheel_position = 0.0

        # 创建对象
        # 实例化双腿关节位置控制话题的发布者对象
        self.command_pub_R1 = rospy.Publisher("/wheel_leg/joint1_position_controller/command", Float64, queue_size=10)
        self.command_pub_R2 = rospy.Publisher("/wheel_leg/joint2_position_controller/command", Float64, queue_size=10)
        self.command_pub_L1 = rospy.Publisher("/wheel_leg/joint4_position_controller/command", Float64, queue_size=10)
        self.command_pub_L2 = rospy.Publisher("/wheel_leg/joint5_position_controller/command", Float64, queue_size=10)
        # 实例化左右轮力矩控制话题的发布者对象
        self.command_pub_R3 = rospy.Publisher("/wheel_leg/joint3_position_controller/command", Float64, queue_size=10)
        self.command_pub_L3 = rospy.Publisher("/wheel_leg/joint6_position_controller/command", Float64, queue_size=10) 
        # 实例化关节状态话题的订阅者对象
        self.state_sub_R1 = rospy.Subscriber("/wheel_leg/joint1_position_controller/state", JointControllerState, self.joint1_position_callback)
        self.state_sub_R2 = rospy.Subscriber("/wheel_leg/joint2_position_controller/state", JointControllerState, self.joint2_position_callback)
        self.state_sub_L1 = rospy.Subscriber("/wheel_leg/joint4_position_controller/state", JointControllerState, self.joint4_position_callback)
        self.state_sub_L2 = rospy.Subscriber("/wheel_leg/joint5_position_controller/state", JointControllerState, self.joint5_position_callback)
        self.state_sub_R3 = rospy.Subscriber("/wheel_leg/joint3_position_controller/state", JointControllerState, self.joint3_position_callback)
        self.state_sub_L3 = rospy.Subscriber("/wheel_leg/joint6_position_controller/state", JointControllerState, self.joint6_position_callback)
        self.state_sub    = rospy.Subscriber('/wheel_leg/joint_states', JointState, self.robot_state_callback)  # 获取机器人的位置与速度
        # 订阅imu（为了获取倾斜角度的值）
        self.theta=rospy.Subscriber("/wheel_leg/imu", Imu, self.imu_data)


        # 说明：LQR控制需要参数：theta、theta_dot、y、y_dot,将这四个值放在向量current_state中
        #
        # 初始化参数
        self.current_state = None# 机器人状态变量X的当前值，初始化为None
        self.desired_state = np.array([0., 0., 0., 0]) #机器人状态变量X的期望值[0., 0., 0., 0.][0.01, 0., 100, 1.]
        self.command_msg = Float64()#lqr控制率
    

    def joint1_position_callback(self,data):
        pass  # 这是空的回调函数，仅作为接口，可将获得的关节位置或力矩信息进行处理
    def joint2_position_callback(self,data):
        pass
    def joint3_position_callback(self,data):
        pass
    def joint4_position_callback(self,data):
        pass
    def joint5_position_callback(self,data):
        pass
    def joint6_position_callback(self,data):
        pass
   
    def robot_state_callback(self, data):
        if self.current_state is None:
            self.current_state = np.array([0., 0., 0., 0.])
        # 从消息中提取左轮和右轮的速度信息
        left_wheel_index = data.name.index("L3_joint")  # 左轮关节
        right_wheel_index = data.name.index("R3_joint")  # 右轮关节
        self.left_wheel_position = -data.position[left_wheel_index]  # 左轮位置（弧度）
        self.right_wheel_position = data.position[right_wheel_index]  # 右轮位置（弧度）
        self.left_wheel_velocity = -data.velocity[left_wheel_index]  # 左轮速度（弧度/秒）#这里左轮速度是负的，要进行取负处理！
        self.right_wheel_velocity = data.velocity[right_wheel_index]  # 右轮速度（弧度/秒）
        robot_x_position = (self.left_wheel_position + self.right_wheel_position) * wheel_radius / 2.0
        robot_x_velocity = (self.left_wheel_velocity + self.right_wheel_velocity) * wheel_radius / 2.0
        self.current_state[2] = robot_x_position
        self.current_state[3] = robot_x_velocity
        # rospy.loginfo_throttle(2, f'当前位置为: {(self.current_state[2])}')
        # rospy.loginfo_throttle(2, f'当前速度为: {(self.current_state[3])}')
        # rospy.loginfo("当前速度为%.3f",self.current_state[3])

    def imu_data(self,imu_data):
        if self.current_state is None:
            self.current_state = np.array([0., 0., 0., 0.])
        # 下面定义了机器人在base_link上的imu相关接口，可直接调用
        # 读取机器人imu的角速度
        w_x = imu_data.angular_velocity.x
        w_y = imu_data.angular_velocity.y
        w_z = imu_data.angular_velocity.z

        # 读取机器人imu的线加速度
        a_x = imu_data.linear_acceleration.x
        a_y = imu_data.linear_acceleration.y
        a_z = imu_data.linear_acceleration.z
        
        # 读取机器人imu的四元素
        x = imu_data.orientation.x
        y = imu_data.orientation.y
        z = imu_data.orientation.z
        w = imu_data.orientation.w

        # 将四元素转化为欧拉角并对实际情况进行数据处理
        rpy_angle = [0, 0, 0]
        rpy_angle[0] = math.atan2(2 * (w * x + y * z), 1 - 2 * (x**2 + y**2))
        rpy_angle[1] = math.asin(2 * (w * y - z * x))
        rpy_angle[2] = math.atan2(2 * (w * z + x * y), 1 - 2 * (y**2 + z**2))
    
        self.current_state[0] = rpy_angle[1]
        self.current_state[1] = w_y
        rospy.loginfo("当前偏移角为: %.3f度",math.degrees(rpy_angle[1]))
        # rospy.loginfo_throttle(2, f'当前倾角为: {math.degrees(self.current_state[0])}')
        return


            
    def balance(self):
        if self.current_state is not None:
            # U=K*（Xd-X）
            self.command_msg.data = np.matmul(K, (self.desired_state - self.current_state))
            # 发布计算的平衡力矩值至力矩控制话题（即给机器人输入力矩值）
            left_command=self.command_msg.data
            right_command=-self.command_msg.data
            self.command_pub_R3.publish(left_command)
            self.command_pub_L3.publish(right_command)
            # rospy.loginfo_throttle(2, f'当前控制率为: {self.command_msg.data}')



def main():
    b = LQR_Controller()
    while not rospy.is_shutdown():
        # 将膝髋关节的位置设置为0
        b.command_pub_L1.publish(0.)
        b.command_pub_L2.publish(0.)
        b.command_pub_R1.publish(0.)
        b.command_pub_R2.publish(0.)
        b.balance()  
        b.rate.sleep()        

if __name__ == '__main__':
    main()
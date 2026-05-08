
import os
import sys, time, math
import numpy as np
import PSpincalc as sp
import rclpy
from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.srv import SpawnEntity
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose


class SimpleController(Node):

    def __init__(self):
        super().__init__('simple_controller')
        
        self.subscription = self.create_subscription(
            Pose,
            'dolly1/goal',
            self.goal_callback,
            10)
        self.subscription  # prevent unused variable warning
        
        self.subscription = self.create_subscription(
            Odometry,
            'dolly1/odom',
            self.odom_callback,
            10)
        self.subscription  # prevent unused variable warning                
                       
        self.cmd_pub = self.create_publisher(Twist, 'dolly1/cmd_vel', 2)
        self.vel_msg = Twist()       
         	   
    def goal_callback(self, goal_pose):
        #self.get_logger().info('I heard: "%s"' % goal_pose)
        goal=goal_pose.position       
        global vLast,pos,theta
        wgain = 2.0
        vconst=2.0
        distThresh = 0.5
        X = pos.x
        Y = pos.y
        v=0.0
        w=0.0
        vtune = 8
        distance = math.sqrt((X-goal.x)**2 + (Y-goal.y)**2)       
        if distance > distThresh:
         	 # v = vconst - vconst/d
         	 v = min(vconst,(distance*vconst)/vtune)
         	 desireYaw = math.atan2(goal.y-Y,goal.x-X)
         	 
         	 #self.get_logger().info('I desireYaw: "%s"' % desireYaw) 
         	 u = desireYaw-theta
         	 #self.get_logger().info('I u: "%s"' % u) 
         	 bound = math.atan2(math.sin(u),math.cos(u))
         	 #self.get_logger().info('I bound: "%s"' % bound) 
         	 w = min(0.4,max(-0.4,wgain*bound))
         	 #self.get_logger().info('Going to Goal: "%s"' %goal)

         	 if (-1.0 < bound) and (bound < 1.0):
         	 	pass
         	 	#self.get_logger().info('FRONT..')
         	 else:
         	 	#self.get_logger().info('BACK..')
         	 	v=0.0
         	 	if bound > 0:
         	 		w=0.4
         	 	else:
         	 		w=-0.4
         	 		
        if abs(v - vLast) > 0.3:
         	v = vLast+ 0.3*(-1 if v-vLast<0 else 1)
        vLast = v      
        self.vel_msg.linear.x = v
        self.vel_msg.angular.z = w
        self.get_logger().info('Going with v: "%s"'%v)
        self.get_logger().info('Going with w: "%s"'%w)
        self.cmd_pub.publish(self.vel_msg)          	        
        
    def odom_callback(self, message):
        #self.get_logger().info('I heard: "%s"' % message)   
        global pos,theta
        pos = message.pose.pose.position
        quat = message.pose.pose.orientation 
        quaternion = np.array([quat.w, quat.x, quat.y, quat.z])
        angles = sp.Q2EA(quaternion, EulerOrder="zyx", ignoreAllChk=True)[0]
        #q = Quaternion(quat.w, quat.x, quat.y, quat.z)
        #angles=quat2euler(*q, degrees=True)
        theta = angles[0]
        #self.get_logger().info('I theta: "%s"' % theta)   
        # now = rospy.get_rostime()
        # rospy.loginfo("Current time %i %i", now.secs, now.nsecs)                     
        
      
                
        
def main(args=None):
    rclpy.init(args=args)
    global vLast
    vLast=0.0
    simple_controller = SimpleController()

    rclpy.spin(simple_controller)

    simple_controller.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
    
    







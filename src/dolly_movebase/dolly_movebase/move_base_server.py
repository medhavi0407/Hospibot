# Copyright 2019 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
import os
import threading
import sys, time, math
import numpy as np
from action_interface.action import Move

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

import PSpincalc as sp
import rclpy
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose


class MoveBaseServer(Node):
    """Minimal action server that processes one goal at a time."""

    def __init__(self):
        super().__init__('move_base_server')

        self._goal_handle = None
        self._goal_lock = threading.Lock()
        self._action_server = ActionServer(
            self,
            Move,
            'move',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            handle_accepted_callback=self.handle_accepted_callback,
            cancel_callback=self.cancel_callback,
            callback_group=ReentrantCallbackGroup())
        self.subscription = self.create_subscription(
            Odometry,
            'odometry',
            self.odom_callback,
            10)
        self.subscription  # prevent unused variable warning                
                       
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 2)
        global vLast,theta,pos,vel_msg
        vel_msg = Twist()
        pos= Odometry()
        pos.pose.pose.position.x=0.0;pos.pose.pose.position.y=0.0
        vLast=0.0
        theta=0.0

    def destroy(self):
        self._action_server.destroy()
        super().destroy_node()

    def goal_callback(self, goal_request):
        """Accept or reject a client request to begin an action."""
        self.get_logger().info('Received goal request')
        return GoalResponse.ACCEPT

    def handle_accepted_callback(self, goal_handle):
        with self._goal_lock:
            # This server only allows one goal at a time
            if self._goal_handle is not None and self._goal_handle.is_active:
                self.get_logger().info('Aborting previous goal')
                # Abort the existing goal
                self._goal_handle.abort()
            self._goal_handle = goal_handle

        goal_handle.execute()

    def cancel_callback(self, goal):
        """Accept or reject a client request to cancel an action."""
        self.get_logger().info('Received cancel request')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        """Execute the goal."""
        self.get_logger().info('Executing goal...')
        
        # Append the seeds for the Move sequence
        feedback_msg = Move.Feedback()
        feedback_msg.sequence = [2.0, 1.0]
        status=0
        # Start executing the action
        while(status==0):
            # If goal is flagged as no longer active (ie. another goal was accepted),
            # then stop executing
            if not goal_handle.is_active:
                self.get_logger().info('Goal aborted')
                return Move.Result()

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('Goal canceled')
                return Move.Result()

            # Update Move sequence
            #goal_handle.request.x=goal_handle.request.x-1
            pos,status=self.moveto(goal_handle)
            #feedback_msg.sequence.append(feedback_msg.sequence[i] + feedback_msg.sequence[i-1])
            feedback_msg.sequence = [pos.x, pos.y]

            #self.get_logger().info('Publishing feedback: {0}'.format(feedback_msg.sequence))

            # Publish the feedback
            goal_handle.publish_feedback(feedback_msg)

            # Sleep for demonstration purposes
            time.sleep(0.5)

        goal_handle.succeed()

        # Populate result message
        result = Move.Result()
        result.sequence = feedback_msg.sequence

        #self.get_logger().info('Returning result: {0}'.format(result.sequence))

        return result

         	   
    def moveto(self, goal):
        #self.get_logger().info('I goal: "%s"' % goal)      
        global vLast,pos,theta,vel_msg
        wgain = 5.0
        vconst = 3.0
        distThresh = 0.5
        X = pos.x
        Y = pos.y
        v=0.0
        w=0.0
        status=0
        vtune = 2
        distance = math.sqrt((X-goal.request.x)**2 + (Y-goal.request.y)**2)       
        if distance > distThresh:
         	 # v = vconst - vconst/d
            v = min(vconst,(distance*vconst)/vtune)
            desireYaw = math.atan2(goal.request.y-Y,goal.request.x-X)
         	#self.get_logger().info('yaw: "%s"'%desireYaw)
            u = desireYaw-theta
         	#self.get_logger().info('u: "%s"' %u)
            bound = math.atan2(math.sin(u),math.cos(u))
            #self.get_logger().info('bound : "%s"' %bound)
            w = min(0.4,max(-0.5,wgain*bound))
            #self.get_logger().info('Going to Goal: "%s"' %goal)
            if (-0.3 < bound) and (bound < 0.3):
                pass
         	 	#self.get_logger().info('FRONT..')
            else:
                self.get_logger().info('BACK..')
                v = 0.0
                if bound > 0:
                    w = 0.4
                else:
                    w = -0.4       	 	
         	 	        	 
        if abs(v - vLast) > 0.1:
            v = vLast+ 0.1*(-1 if v-vLast<0 else 1)
        vLast = v            
        vel_msg.linear.x = v
        vel_msg.angular.z = w
        self.get_logger().info('Going with v: "%s"'%v)
        self.get_logger().info('Going with w: "%s"'%w)
        self.cmd_pub.publish(vel_msg)
        if v==0 and w==0:
            status=1
        return pos,status 
        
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

    action_server = MoveBaseServer()

    # We use a MultiThreadedExecutor to handle incoming goal requests concurrently
    executor = MultiThreadedExecutor()
    rclpy.spin(action_server, executor=executor)

    action_server.destroy()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

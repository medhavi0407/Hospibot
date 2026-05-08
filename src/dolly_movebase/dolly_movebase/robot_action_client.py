# Copyright 2018 Open Source Robotics Foundation, Inc.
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

from action_msgs.msg import GoalStatus
from action_interface.action import Move
import sys
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rmf_fleet_msgs.msg import RobotState
from rmf_fleet_msgs.msg import RobotMode
from rmf_fleet_msgs.msg import PathRequest, Location
from Search_2D.Best_First import BestFirst
from Search_2D import plotting, env


class RobotActionClient(Node):

    def __init__(self):
        super().__init__('robot_action_client')
        # Get the full namespace, e.g., '/fleet1/dolly1'
        full_namespace = self.get_namespace()

        # Split the namespace into fleet and robot names
        namespace_parts = full_namespace.strip('/').split('/')
        
        if len(namespace_parts) == 2:  # Expected format: /fleetX/robotY
            self.fleet_name = namespace_parts[0]
            self.robot_name = namespace_parts[1]
        else:
            self.fleet_name = "unknown"
            self.robot_name = "unknown"
            
        self._action_client = ActionClient(self, Move, 'move')
        self.subscription = self.create_subscription(
            Pose,
            'goal',
            self.goal_callback,
            10)
        self.subscription = self.create_subscription(
            PathRequest,
            'path',
            self.path_callback,
            10)            
        self.subscription  # prevent unused variable warning  
        
        self.subscription = self.create_subscription(
            Odometry,
            'odometry',
            self.odom_callback,
            10)
        self.subscription  # prevent unused variable warning
        
        #self.fleet_name = "fleet1"
        self.state_pub = self.create_publisher(
        RobotState,
        '/'+self.fleet_name+'/robot_state',
         10)

        self.path_pub = self.create_publisher(
        PathRequest,
        'path',
         5)
         
        self.state = RobotState()
        self.state.name = self.robot_name
        self.state.model = ''
        self.state.task_id = ''
        self.mode = RobotMode()
        self.mode.mode= 2
        self.state.mode = self.mode
        self.state.battery_percent = 79.0
        #self.state.location
        #self.state.path
        
        self.timer = self.create_timer(1, self.timer_callback)
        
        self.goal_msg = Move.Goal()
        self.path=None
        self.path_reached = 0
        self.path_length = None

        self.plot = None
        

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            self.mutex = 0
            return

        self.get_logger().info('Goal accepted by server')
        self.mutex=1

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback):
        self.get_logger().info('Received feedback: {0}'.format(feedback.feedback.sequence))


    def get_result_callback(self, future):
        result = future.result().result
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Goal succeeded! Result: {0}'.format(result.sequence))
            if self.path_length != None:
            	if self.path_reached < self.path_length:
                    self.path_reached=self.path_reached+1
                    self.get_logger().info('Executing path waypoint: {0}'.format(self.path_reached))
                    self.send_goal(self.path[self.path_reached-1])
            	
            	
        else:
            self.get_logger().info('Goal failed with status: {0}'.format(status))

        # Shutdown after receiving a result
        #rclpy.shutdown()

    def send_goal(self,goal):
        self.get_logger().info('Waiting for action server...')
        self._action_client.wait_for_server()
        
        self.goal_msg.x = goal.x
        self.goal_msg.y = goal.y

        self.get_logger().info('Sending goal request...')

        self._send_goal_future = self._action_client.send_goal_async(
            self.goal_msg,
            feedback_callback=self.feedback_callback)

        self._send_goal_future.add_done_callback(self.goal_response_callback)
        
    def odom_callback(self, message):
        #self.get_logger().info('I heard: "%s"' % message)   
        pos = message.pose.pose.position
        self.state.location.x=pos.x
        self.state.location.y=pos.y
        self.state.location.level_name='L1' 
    
    def timer_callback(self):     
        self.state_pub.publish(self.state)
        #if self.plot != None:
           #self.plot.animation(self.path, self.visited, "Best-first Searching")  # animation

        
    def goal_callback(self, goal_pose):
        #self.get_logger().info('Goal accepted :)')
        goal=goal_pose.position
        # convert goal intoo path (avoiding obstacles) finding
        '''path_got = self.convert_goal_to_path_in_map(goal)
        print ('path-->',path_got)
        msg = PathRequest()
        msg.path = []
        print ('send_path-->')
        for i in range(0, len(path_got)):
            new_wp = Location()
            new_wp.x = float(path_got[i][0]/10)
            new_wp.y = float(path_got[i][1]/10)
            #new_wp.yaw = 0.5
            #new_wp.level_name = 'L1'
            msg.path.append(new_wp)
            print (new_wp.x, new_wp.y)
        #print(msg.path)
        self.path_pub.publish(msg)'''
        self.send_goal(goal)

    def convert_goal_to_path_in_map(self, goal):
        s_start = (int(self.state.location.x)*10, int(self.state.location.y)*10)
        s_goal = (int(goal.x)*10, int(goal.y)*10)
        BF = BestFirst(s_start, s_goal, 'euclidean')
        #self.plot = plotting.Plotting(s_start, s_goal)
        path, visited = BF.searching()

        my_path = []
        last_slope = 0.0
        lth = len(path)
        if lth != 0 and lth >= 2:
            first = path[lth-1]
            if first[0]-path[lth-2][0] != 0:
                last_slope = (first[1]-path[lth-2][1]) / (first[0]-path[lth-2][0])
            else:
               last_slope = 5000.0

        #print('path:--> {path}'.format_map(locals()))

        for g in range(lth-2,0,-1):
            if first[0]-path[g][0] != 0:
                slope = (first[1]-path[g][1]) / (first[0]-path[g][0])
            else:
                slope = 5000

            if slope != last_slope:
                #print('first:-----------------------------> {first}'.format_map(locals()))
                first = path[g+1]
                my_path.append(first)
                if first[0]-path[g][0] != 0:
                    slope = (first[1]-path[g][1]) / (first[0]-path[g][0])
                else:
                    slope = 5000
                last_slope = slope
            if g == 1:
                first = path[0]
                my_path.append(first)
                break
        return my_path

        
    def path_callback(self, path_request):
        self.path = path_request.path
        self.path_length = len(self.path)
        if self.path_length >=1:
            self.path_reached = 1
            self.send_goal(self.path[0])
            self.get_logger().info('Executing Path waypoint: {0}'.format(self.path_reached))
        else:
            print ('Empty Path request')  


def main(args=None):
    rclpy.init(args=args)

    action_client = RobotActionClient()

    #action_client.send_goal()

    rclpy.spin(action_client)


if __name__ == '__main__':
    main()


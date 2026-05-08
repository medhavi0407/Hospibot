
import os
import sys, time, math
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rmf_fleet_msgs.msg import DestinationRequest
from rmf_fleet_msgs.msg import FleetState, RobotState
from rmf_fleet_msgs.msg import PathRequest
from geometry_msgs.msg import Pose


class FleetServer(Node):

    def __init__(self):
        super().__init__('fleet_server')
        
        '''self.declare_parameter('dolly1.br', [0, 0, 20, 20])
        self.declare_parameter('dolly1.ngb', ['dolly2','dolly3'])
        self.declare_parameter('dolly2.br', [0, 20, 20, 40])
        self.declare_parameter('dolly2.ngb', ['dolly1','dolly4'])
        self.declare_parameter('dolly3.br', [20, 0, 40, 20])
        self.declare_parameter('dolly3.ngb', ['dolly1','dolly4'])
        self.declare_parameter('dolly4.br', [20, 20, 40, 40])
        self.declare_parameter('dolly4.ngb', ['dolly2','dolly3'])'''

        destination_request_topic='/robot_destination_requests'
        self.subscription = self.create_subscription(
            DestinationRequest,
            destination_request_topic,
            self.handle_destination_request,
            2)
        path_request_topic='/robot_path_requests'
        self.subscription = self.create_subscription(
            PathRequest,
            path_request_topic,
            self.handle_path_request,
            2)            

        self.subscription = self.create_subscription(
            RobotState,
             '/fleet1/robot_state',
            self.robot_state_callback,
            2)   
        self.fleet_state_pub = self.create_publisher(
        FleetState,
        '/fleet_states',
         10)         
        
        
        self.goal = Pose()
        self.fleet_state = FleetState()
        self.fleet_state.robots = []
        
        self.timer = self.create_timer(3, self.timer_callback) 
        
        self.all_robots = {}         
         	   
    def handle_destination_request(self, destination_request):
        self.get_logger().info('Got Destination_request: "%s"' % destination_request)
        msg=destination_request
        if 1:
        	self.goal.position.x = msg.destination.x
        	self.goal.position.y = msg.destination.y
        	self.goal.position.z = 0.0  
        	send_goal = self.create_publisher(Pose, msg.fleet_name+'/'+msg.robot_name+'/goal', 2)
        	send_goal.publish(self.goal)
        
    def handle_path_request(self, path_request):
        self.get_logger().info('Got Path_request')
        msg=path_request
        if 1:
        	send_path = self.create_publisher(PathRequest, msg.fleet_name+'/'+msg.robot_name+'/path', 2)
        	send_path.publish(path_request)  
        
    def robot_state_callback(self, robot_states): 
    	#self.get_logger().info('msg {0}'.format(robot_states))
    	self.all_robots[robot_states.name] = robot_states
    	#self.get_logger().info('Dict {0}'.format(self.all_robots))
    	
    def timer_callback(self):
    	for key in self.all_robots:
    		i = 0
    		self.fleet_state.robots.append( self.all_robots[key])
    		i = i + 1
    	self.fleet_state.name = "fleet1"
    	self.fleet_state_pub.publish(self.fleet_state)
    	#self.get_logger().info('Exe {0}'.format(len(self.fleet_state.robots)) )
    	self.fleet_state.robots.clear()
    	            
                	                           
        
      
def main(args=None):
    rclpy.init(args=args)
    fleet_server = FleetServer()

    rclpy.spin(fleet_server)

    fleet_server.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
    
    







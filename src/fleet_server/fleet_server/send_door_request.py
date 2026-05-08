#!/usr/bin/env python3
 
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

import sys
import json
import argparse

import rclpy
from rclpy.node import Node

from rmf_door_msgs.msg import DoorMode
from rmf_door_msgs.msg import DoorRequest,DoorState




def main(argv = sys.argv):
    '''
    Example door request:
    	requbuiltin_interfaces/Time request_time
	string requester_id
	string door_name
	DoorMode requested_mode
    '''
    parser = argparse.ArgumentParser()
    parser.add_argument('-d', '--door-name')
    parser.add_argument('-m', '--mode')
    args = parser.parse_args(argv[1:])

    rclpy.init()
    node = rclpy.create_node('send_door_request_node')
    pub = node.create_publisher(DoorRequest, '/door_requests', 10)

    msg = DoorRequest()
    mode = DoorMode()
    mode.value = int(args.mode)
    #msg.request_time = ''
    #msg.requester_id = 'me'
    msg.door_name = args.door_name
    msg.requested_mode = mode
      

    rclpy.spin_once(node, timeout_sec=2.0)
    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.5)
    print('all done!')


if __name__ == '__main__':
    main(sys.argv)

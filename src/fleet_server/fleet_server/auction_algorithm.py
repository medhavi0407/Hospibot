#!/usr/bin/env python3
"""
HospiBot-AI — Auction-Based Task Allocation Algorithm
======================================================
"""

import math
import json
import time
import threading
from dataclasses import dataclass, field
from typing import Optional
from enum import Enum

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# ── ENUMS ────────────────────────────────────────────────────────────────────

class RobotStatus(Enum):
    IDLE       = "idle"
    MOVING     = "moving"
    EXECUTING  = "executing"
    RETURNING  = "returning"

class TaskStatus(Enum):
    PENDING    = "pending"
    ASSIGNED   = "assigned"
    EXECUTING  = "executing"
    DONE       = "done"
    QUEUED     = "queued"

class Priority(Enum):
    NORMAL = "NORMAL"
    HIGH   = "HIGH"

# ── CONSTANTS ────────────────────────────────────────────────────────────────

# Matched to our safe 0.6 top speed
ROBOT_SPEED    = 0.6   # m/s
GOAL_TOLERANCE = 0.4   # meters

W_ETA      = 0.55   
W_ENERGY   = 0.25   
W_PRIORITY = -2.0   
W_HYBRID   = 0.5    

BATTERY_IDLE      = 0.02
BATTERY_MOVING    = 0.18
BATTERY_EXECUTING = 0.08
BATTERY_MINIMUM   = 5.0

TASK_CAPABILITIES = {
    "ward_cleaning":     ["cleaner", "hybrid"],
    "waste_disposal":    ["cleaner", "hybrid"],
    "mop_floor":         ["cleaner", "hybrid"],
    "sanitize_room":     ["cleaner", "hybrid"],
    "biomedical_waste":  ["cleaner", "hybrid"],
    "lab_pickup":        ["sample",  "hybrid"],
    "blood_sample":      ["sample",  "hybrid"],
    "specimen_delivery": ["sample",  "hybrid"],
    "medicine_delivery": ["sample",  "hybrid"],
    "xray_sample":       ["sample",  "hybrid"],
    "pathology_pickup":  ["sample",  "hybrid"],
    "patient_transport": ["hybrid"],
    "equipment_deliver": ["hybrid"],
}

LOCATIONS = {
    "Nurse Station":     {"x":  0.0,  "y":  1.5},
    "Patient Room L1":   {"x": -10.5, "y":  0.8},
    "Patient Room L2":   {"x": -10.5, "y": -3.2},
    "Patient Room L3":   {"x": -10.5, "y": -7.0},
    "Patient Room L4":   {"x": -10.5, "y": -13.6},
    "Patient Room L5":   {"x": -10.5, "y": -17.6},
    "Patient Room L6":   {"x": -10.5, "y": -21.8},
    "Patient Room R1":   {"x":  10.5, "y": -2.0},
    "Patient Room R2":   {"x":  10.5, "y": -7.4},
    "Patient Room R3":   {"x":  10.5, "y": -14.2},
    "Patient Room R4":   {"x":  10.5, "y": -17.9},
    "Patient Room R5":   {"x":  10.5, "y": -21.4},
    "Patient Room R6":   {"x":  10.5, "y": -26.2},
    "Left Ward":         {"x": -10.5, "y":  5.5},
    "Right Ward":        {"x":  10.5, "y":  5.5},
    "OR Room":           {"x":  0.0,  "y": -20.0},
    "Exam Room Left":    {"x": -2.0,  "y": -5.5},
    "Exam Room Right":   {"x":  2.0,  "y": -5.5},
    "Bathroom":          {"x":  0.0,  "y": -11.8},
    "Storage Left":      {"x": -10.1, "y": -10.5},
    "Storage Right":     {"x":  10.3, "y": -10.6},
    "Storage North":     {"x": -10.6, "y":  15.0},
    "Staff Break Room":  {"x": -10.5, "y": -28.5},
    "Elevator":          {"x":  0.0,  "y":  19.4},
    "Waiting Room":      {"x": -6.5,  "y":  7.2},
    "Corridor Center":   {"x":  0.0,  "y":  3.5},
}

# ── DATA CLASSES ─────────────────────────────────────────────────────────────

@dataclass
class Position:
    x: float = 0.0
    y: float = 0.0
    def distance_to(self, other: "Position") -> float:
        return math.sqrt((self.x - other.x) ** 2 + (self.y - other.y) ** 2)

@dataclass
class Task:
    id:          int
    task_type:   str
    location:    str
    priority:    Priority
    raw_text:    str        = ""
    status:      TaskStatus = TaskStatus.PENDING
    assigned_to: str        = ""
    created_at:  float      = field(default_factory=time.time)

@dataclass
class Bid:
    robot_name:  str
    robot_type:  str
    robot_color: str
    eligible:    bool
    eta:         float  = 0.0
    energy_cost: float  = 0.0
    distance:    float  = 0.0
    score:       float  = 0.0
    reason:      str    = "" 

@dataclass
class AuctionResult:
    task_id:      int
    task_type:    str
    location:     str
    priority:     str
    winner:       str        
    winner_color: str
    all_bids:     list       
    auction_time: str        = ""

@dataclass
class Robot:
    name:       str
    robot_type: str
    color:      str
    pos:        Position
    home:       Position
    status:     RobotStatus = RobotStatus.IDLE
    battery:    float       = 100.0
    task:       Optional[Task] = None

# ── CORE AUCTION ALGORITHM ────────────────────────────────────────────────────

class AuctionAllocator:
    def __init__(self):
        self.robots = self._init_robots()
        self.task_queue = []        
        self.completed_tasks = []
        self.auction_count = 0
        self.lock = threading.Lock()

    def _init_robots(self) -> list:
        return [
            Robot(name="cleaner", robot_type="Cleaner Robot", color="#9ca3af", pos=Position(0.0, 3.5), home=Position(0.0, 3.5)),
            Robot(name="sample", robot_type="Sample Robot", color="#3b82f6", pos=Position(0.0, 1.5), home=Position(0.0, 1.5)),
            Robot(name="hybrid", robot_type="Hybrid Robot", color="#22c55e", pos=Position(4.5, 3.5), home=Position(4.5, 3.5)),
        ]

    def receive_task(self, task: Task) -> Optional[AuctionResult]:
        with self.lock:
            result = self._run_auction(task)
            if result is None:
                task.status = TaskStatus.QUEUED
                self.task_queue.append(task)
            return result

    def _run_auction(self, task: Task) -> Optional[AuctionResult]:
        self.auction_count += 1
        loc_data = LOCATIONS.get(task.location, {"x": 0.0, "y": 0.0})
        task_pos = Position(loc_data["x"], loc_data["y"])

        all_bids = []
        for robot in self.robots:
            bid = self._compute_bid(robot, task, task_pos)
            all_bids.append(bid)

        eligible_bids = [b for b in all_bids if b.eligible]
        if not eligible_bids:
            return None

        eligible_bids.sort(key=lambda b: b.score)
        winning_bid = eligible_bids[0]

        winner_robot = self._get_robot(winning_bid.robot_name)
        winner_robot.status = RobotStatus.MOVING
        winner_robot.task   = task
        task.status         = TaskStatus.ASSIGNED
        task.assigned_to    = winning_bid.robot_name

        return AuctionResult(
            task_id      = task.id,
            task_type    = task.task_type,
            location     = task.location,
            priority     = task.priority.value,
            winner       = winning_bid.robot_name,
            winner_color = winning_bid.robot_color,
            all_bids     = all_bids,
            auction_time = time.strftime("%H:%M:%S"),
        )

    def _compute_bid(self, robot: Robot, task: Task, task_pos: Position) -> Bid:
        capable_robots = TASK_CAPABILITIES.get(task.task_type, ["hybrid"])
        if robot.name not in capable_robots:
            return Bid(robot_name=robot.name, robot_type=robot.robot_type, robot_color=robot.color, eligible=False, reason=f"Cannot perform {task.task_type}")
        if robot.status != RobotStatus.IDLE:
            return Bid(robot_name=robot.name, robot_type=robot.robot_type, robot_color=robot.color, eligible=False, reason=f"Robot is {robot.status.value}")
        if robot.battery <= BATTERY_MINIMUM:
            return Bid(robot_name=robot.name, robot_type=robot.robot_type, robot_color=robot.color, eligible=False, reason=f"Battery too low ({robot.battery:.1f}%)")

        distance = robot.pos.distance_to(task_pos)
        eta = round(distance / ROBOT_SPEED, 2)
        energy_cost = round(distance * 0.25, 2)
        priority_bonus = W_PRIORITY if task.priority == Priority.HIGH else 0.0
        hybrid_penalty = W_HYBRID if robot.name == "hybrid" else 0.0

        score = round((eta * W_ETA) + (energy_cost * W_ENERGY) + priority_bonus + hybrid_penalty, 3)

        return Bid(robot_name=robot.name, robot_type=robot.robot_type, robot_color=robot.color, eligible=True, eta=eta, energy_cost=energy_cost, distance=round(distance, 2), score=score)

    def on_task_complete(self, robot_name: str):
        with self.lock:
            robot = self._get_robot(robot_name)
            if robot:
                robot.status = RobotStatus.IDLE
                robot.task   = None
                self._process_queue()

    def _process_queue(self):
        if not self.task_queue: return
        self.task_queue.sort(key=lambda t: (0 if t.priority == Priority.HIGH else 1, t.created_at))
        assigned = []
        for task in self.task_queue:
            result = self._run_auction(task)
            if result:
                assigned.append(task)
                break
        for task in assigned:
            self.task_queue.remove(task)

    def _get_robot(self, name: str) -> Optional[Robot]:
        return next((r for r in self.robots if r.name == name), None)

    def get_status(self) -> dict:
        return [
            {
                "id":          i,
                "name":        r.name,
                "type":        r.robot_type,
                "color":       r.color,
                "status":      r.status.value,
                "battery":     round(r.battery, 1),
                "position":    {"x": round(r.pos.x, 2), "y": round(r.pos.y, 2)},
                "currentTask": r.task.location if r.task else None,
                "capabilities": list(TASK_CAPABILITIES.keys()) if r.name == "hybrid" else [k for k, v in TASK_CAPABILITIES.items() if r.name in v],
            } for i, r in enumerate(self.robots)
        ]

    def get_queue(self) -> list:
        return [{"id": t.id, "type": t.task_type, "location": t.location, "priority": t.priority.value, "status": t.status.value} for t in self.task_queue]

    def format_result(self, result: AuctionResult) -> dict:
        return {
            "taskId": result.task_id, "winner": result.winner, "winnerColor": result.winner_color, "type": result.task_type, "location": result.location, "priority": result.priority, "auctionTime": result.auction_time,
            "bids": [{"robot": b.robot_name, "type": b.robot_type, "color": b.robot_color, "eligible": b.eligible, "eta": b.eta, "energy": b.energy_cost, "distance": b.distance, "score": b.score, "reason": b.reason} for b in result.all_bids],
        }

# ── ROS 2 NODE INTEGRATION ────────────────────────────────────────────────────

class FleetAuctionNode(Node):
    def __init__(self):
        super().__init__('fleet_auction_server')
        self.allocator = AuctionAllocator()

        self.task_sub = self.create_subscription(String, '/web_task_input', self.task_callback, 10)
        self.auction_pub = self.create_publisher(String, '/auction_results', 10)
        self.status_pub = self.create_publisher(String, '/robot_status', 10)
        self.queue_pub = self.create_publisher(String, '/task_queue', 10)
        self.route_pub = self.create_publisher(String, '/route_request', 10)
        
        # 🚀 Listen for the walkie-talkie signal from the wheels
        self.complete_sub = self.create_subscription(String, '/robot_completed', self.complete_callback, 10)

        self.timer = self.create_timer(1.0, self.publish_state)
        self.get_logger().info("HospiBot-AI Auction Server Online! Linked to Smart Planner.")

    def complete_callback(self, msg):
        robot_map = {'TinyRobot1': 'cleaner', 'TinyRobot2': 'sample', 'TinyRobot3': 'hybrid'}
        if msg.data in robot_map:
            brain_name = robot_map[msg.data]
            self.allocator.on_task_complete(brain_name)
            self.get_logger().info(f"🟢 {brain_name.upper()} is IDLE. Pulling next task from queue...")
            self.publish_state()

    def task_callback(self, msg):
        data = json.loads(msg.data)
        priority = Priority.HIGH if data.get('priority') == 'HIGH' else Priority.NORMAL
        new_task = Task(id=data.get('id', 0), task_type=data.get('type', 'unknown'), location=data.get('location', 'unknown'), priority=priority)

        result = self.allocator.receive_task(new_task)

        if result:
            res_msg = String()
            res_msg.data = json.dumps(self.allocator.format_result(result))
            self.auction_pub.publish(res_msg)

            loc_data = LOCATIONS.get(new_task.location)
            if loc_data:
                robot_map = {'cleaner': 'TinyRobot1', 'sample': 'TinyRobot2', 'hybrid': 'TinyRobot3'}
                winner_robot = self.allocator._get_robot(result.winner)
                
                route_data = {
                    "robot_name": robot_map[result.winner],
                    "task_id": str(result.task_id),
                    "start_x": float(winner_robot.pos.x),
                    "start_y": float(winner_robot.pos.y),
                    "goal_x": float(loc_data['x']),
                    "goal_y": float(loc_data['y'])
                }
                
                msg_route = String()
                msg_route.data = json.dumps(route_data)
                self.route_pub.publish(msg_route)
                self.get_logger().info(f"--> Dispatched {robot_map[result.winner]} from memory to {new_task.location}!")
                
                winner_robot.pos.x = float(loc_data['x'])
                winner_robot.pos.y = float(loc_data['y'])

        self.publish_state()

    def publish_state(self):
        stat_msg = String()
        stat_msg.data = json.dumps(self.allocator.get_status())
        self.status_pub.publish(stat_msg)
        q_msg = String()
        q_msg.data = json.dumps(self.allocator.get_queue())
        self.queue_pub.publish(q_msg)

def main(args=None):
    rclpy.init(args=args)
    node = FleetAuctionNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()

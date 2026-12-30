#!/usr/bin/env python3

import copy
import math
import random
import time
from enum import Enum, auto
from dataclasses import dataclass

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool
from std_srvs.srv import Empty, Trigger
import tf2_geometry_msgs  # Registers PoseStamped transforms with tf2.
from tf2_ros import Buffer, TransformException, TransformListener

from numpy import argmax

class TrainingPhase(Enum):
    IDLE = auto()
    NEED_RESET = auto()
    RESETTING = auto()
    WAITING_FOR_LOCALIZATION = auto()
    SETTLING_AFTER_RESET = auto()
    NEED_GOAL = auto()
    WAITING_FOR_PLAN = auto()
    EXECUTING = auto()

def make_twist(vel_linear: list[float], vel_angular: list[float]) -> Twist:
    twist = Twist()
    
    twist.linear.x = vel_linear[0]
    twist.linear.y = vel_linear[1]
    twist.linear.z = vel_linear[2]
    
    twist.angular.x = vel_angular[0]
    twist.angular.y = vel_angular[1]
    twist.angular.z = vel_angular[2]
    
    return twist
        
class State(Enum):
    HARD_LEFT = auto()
    LEFT = auto()
    LIGHT_LEFT = auto()
    #MID_LEFT = auto()
    MID = auto()
    #MID_RIGHT = auto()
    LIGHT_RIGHT = auto()
    RIGHT = auto()
    HARD_RIGHT = auto()

class Action(Enum):
    TURN_HARD_LEFT = auto()
    TURN_LEFT = auto()
    DRIVE_LEFT = auto()
    DRIVE_FORWARD = auto()
    DRIVE_FORWARD_HARD = auto()
    DRIVE_RIGHT = auto()
    TURN_RIGHT = auto()
    TURN_HARD_RIGHT = auto()

action_twist = {
    Action.TURN_HARD_LEFT: make_twist(vel_linear = [0.0,0.0,0.0],vel_angular = [0.0,0.0,8.0]),
    Action.TURN_LEFT: make_twist(vel_linear = [0.0,0.0,0.0],vel_angular = [0.0,0.0,4.0]),
    Action.DRIVE_LEFT: make_twist(vel_linear = [0.4,0.0,0.0],vel_angular = [0.0,0.0,2.0]),
    Action.DRIVE_FORWARD: make_twist(vel_linear = [0.5,0.0,0.0],vel_angular = [0.0,0.0,0.0]),
    Action.DRIVE_FORWARD_HARD: make_twist(vel_linear = [1.2,0.0,0.0],vel_angular = [0.0,0.0,0.0]),
    Action.DRIVE_RIGHT: make_twist(vel_linear = [0.4,0.0,0.0],vel_angular = [0.0,0.0,-2.0]),
    Action.TURN_RIGHT: make_twist(vel_linear = [0.0,0.0,0.0],vel_angular = [0.0,0.0,-4.0]),
    Action.TURN_HARD_RIGHT: make_twist(vel_linear = [0.0,0.0,0.0],vel_angular = [0.0,0.0,-8.0])
}

rewards = {
    "Goal": 20,
    "Collision": -60,
    "Drove Off": -40,
    "Distance": 2,
    "Angle": 0.01
}

ALPHA = 0.15
GAMMA = 0.97

EPSILON = 0.9
EPSILON_MIN = 0.3
EPSILON_DECREASE = 0.99

PRINT_BEST_ACTIONS = True

class PathFollower(Node):
    def best_actions(self):
        if(not PRINT_BEST_ACTIONS):
            return None
        for state in list(State):
            self.get_logger().info(f"{state}: {self.choose_action(state)}")
    
    def __init__(self) -> None:
        super().__init__('path_follower')

        self.epsilon = EPSILON
        self.reset_settle_time = self.declare_parameter('reset_settle_time', 1.0).value
        self.path_settle_time = self.declare_parameter('path_settle_time', 1.0).value
        self.q_file = self.declare_parameter('q_file', '/home/lipsum/nmsi_ws/src/NMSI/nmsi_lab/src/q_table.txt').value
        random_seed = self.declare_parameter('random_seed', 42).value
        if not 0.0 <= self.epsilon <= 1.0:
            raise ValueError('epsilon must be between 0 and 1')
        if (not math.isfinite(self.reset_settle_time) or self.reset_settle_time < 0.0
                or not math.isfinite(self.path_settle_time) or self.path_settle_time < 0.0):
            raise ValueError('Settling times must be finite and nonnegative')

        self.fixed_frame = 'map'
        self.robot_frame = 'base_link'
        self.head_radius = 0.4
        # TODO: dobierz liczbę akcji i utrzymaj zgodność tablicy Q oraz formatu pliku.
        self.action_count = len(list(Action))
        self.state_count = len(list(State))
        self.q_table: dict[State, list[float]] = {}
        self.random = random.Random(random_seed)
        self.load_q_table(self.q_file)
        self.goal_tolerance = 0.4
        self.state_thresholds = (-90,-45,-15,15,45,90)

        self.path: Path | None = None
        self.map: OccupancyGrid | None = None
        self.collided: bool | None = None
        self.training = False
        self.training_phase = TrainingPhase.IDLE
        self.localization_after = self.get_clock().now()
        self.reset_settling_started = self.get_clock().now()
        self.path_received_at = self.get_clock().now()
        self.phase_started = time.monotonic()
        self.training_goal = PoseStamped()
        self.previous_state: State | None = None
        self.previous_distance: int | None = None
        self.previous_angle: int | None = None
        self.previous_action = 0
        self.episode_steps = 0
        self.failed_plans = 0
        self.pose_id = 1
        
        self.n_episodes = 0

        latched_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscription = self.create_subscription(Path, '/path', self.path_callback, 10)
        self.map_subscription = self.create_subscription(
            OccupancyGrid, '/map_dilated', self.map_callback, latched_qos)
        self.amcl_subscription = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_callback, 10)
        self.collision_subscription = self.create_subscription(
            Bool, '/collision', self.collision_callback, latched_qos)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.goal_publisher = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.stop_service = self.create_service(
            Trigger, '/stop_path_follower', self.stop_callback)
        self.learn_service = self.create_service(
            Trigger, '/start_learning', self.learn_callback)
        self.qtable_reset_service = self.create_service(
            Trigger, '/reset_qtable', self.qtable_reset_callback)
        self.follow_service = self.create_service(
            Trigger, '/start_following', self.follow_callback)
        self.reset_client = self.create_client(Trigger, '/random_reset')
        self.amcl_update_client = self.create_client(Empty, '/request_nomotion_update')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(0.1, self.follow_path)

    def path_callback(self, path: Path) -> None:
        if not path.poses:
            self.clear_path()
            return
        if len(path.poses) < 2:
            self.get_logger().error(
                f'Path is too short, it has only {len(path.poses)} points and should have at least 2')
            return
        goal = path.poses[-1].pose.position
        expected = self.training_goal.pose.position
        if self.training and (
                self.training_phase != TrainingPhase.WAITING_FOR_PLAN
                or math.hypot(goal.x - expected.x, goal.y - expected.y) > 0.001):
            return
        self.stop_moving()
        self.previous_state = None
        self.episode_steps = 0
        self.pose_id = 1
        self.path = path
        self.path_received_at = self.get_clock().now()
        self.get_logger().info(
            f'Path registered. Goal: ({goal.x:.2f}, {goal.y:.2f}, {goal.z:.2f})')
        if self.training:
            self.failed_plans = 0
            self.training_phase = TrainingPhase.EXECUTING

    def map_callback(self, msg: OccupancyGrid) -> None:
        self.map = msg

    def amcl_callback(self, msg: PoseWithCovarianceStamped) -> None:
        if (self.training and self.training_phase == TrainingPhase.WAITING_FOR_LOCALIZATION
                and Time.from_msg(msg.header.stamp,
                                  clock_type=self.get_clock().clock_type) > self.localization_after):
            self.reset_settling_started = self.get_clock().now()
            self.training_phase = TrainingPhase.SETTLING_AFTER_RESET

    def collision_callback(self, msg: Bool) -> None:
        self.collided = msg.data

    def stop_callback(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self.clear_path()
        response.success = True
        response.message = 'Path follower stopped'
        return response

    def learn_callback(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self.training_phase == TrainingPhase.RESETTING:
            response.message = 'A reset is still in progress'
        elif self.training:
            response.message = 'Already learning'
        else:
            self.clear_path()
            self.training = True
            self.n_episodes = 0
            self.training_phase = TrainingPhase.NEED_RESET
            self.get_logger().info(f'Learning started with epsilon = {self.epsilon:.3f}')
            response.success = True
            response.message = 'Learning started'
        return response
    
    def qtable_reset_callback(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self.q_table = {}
        for i in range(self.state_count):
            self.q_table[State(i+1)] = []
            for j in range(self.action_count):
                self.q_table[State(i+1)].append(1.0)
        self.save_q_table(self.q_file)
        response.success = True
        response.message = 'Reset Q-Table'
        return response

    def follow_callback(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self.training_phase == TrainingPhase.RESETTING:
            response.message = 'A reset is still in progress'
            return response
        if self.training:
            try:
                self.save_q_table(self.q_file)
            except (OSError, RuntimeError) as exc:
                response.message = str(exc)
                self.get_logger().error(str(exc))
                return response
        self.clear_path()
        self.training = False
        self.training_phase = TrainingPhase.IDLE
        response.success = True
        response.message = 'Following mode: waiting for a path'
        return response

    def follow_path(self) -> None: 
        if self.training and self.path is None:
            self.prepare_training_episode()
            return
        if self.path is None or self.collided is None:
            return
        if (self.get_clock().now() - self.path_received_at).nanoseconds < self.path_settle_time * 1e9:
            self.get_logger().info("Settling")
            return
        self.learning_loop()
        

    def prepare_training_episode(self) -> None:
        elapsed = time.monotonic() - self.phase_started
        if self.training_phase == TrainingPhase.NEED_RESET:
            if not self.reset_client.service_is_ready():
                self.get_logger().warning('Waiting for /random_reset', throttle_duration_sec=5.0)
                return
            if not self.amcl_update_client.service_is_ready():
                self.get_logger().warning(
                    'Waiting for /request_nomotion_update', throttle_duration_sec=5.0)
                return
            self.training_phase = TrainingPhase.RESETTING
            self.phase_started = time.monotonic()
            self.reset_client.call_async(Trigger.Request()).add_done_callback(self.reset_complete)
            return
        if self.training_phase == TrainingPhase.RESETTING:
            if elapsed > 20.0:
                self.get_logger().error(
                    'Waiting for random reset to complete; mode changes are blocked',
                    throttle_duration_sec=5.0)
            return
        if self.training_phase == TrainingPhase.WAITING_FOR_LOCALIZATION:
            if elapsed > 15.0:
                self.get_logger().error('AMCL did not publish a fresh pose after reset; learning stopped')
                self.training = False
                self.training_phase = TrainingPhase.IDLE
            return
        if self.training_phase == TrainingPhase.SETTLING_AFTER_RESET:
            if ((self.get_clock().now() - self.reset_settling_started).nanoseconds
                    < self.reset_settle_time * 1e9):
                return
            self.training_phase = TrainingPhase.NEED_GOAL
        if self.training_phase == TrainingPhase.WAITING_FOR_PLAN and elapsed > 1.5:
            self.failed_plans += 1
            if self.failed_plans >= 2:
                self.get_logger().warning(
                    f'No path after {self.failed_plans} attempts; resetting robot position')
                self.training_phase = TrainingPhase.NEED_RESET
                return
            self.get_logger().warning(
                f'No path to random goal ({self.failed_plans}/3); choosing another')
            self.training_phase = TrainingPhase.NEED_GOAL
        if self.training_phase != TrainingPhase.NEED_GOAL or self.collided is not False:
            return
        if self.map is None or not self.map.data:
            self.get_logger().warning('Waiting for /map_dilated', throttle_duration_sec=5.0)
            return
        try:
            robot = self.tf_buffer.lookup_transform(self.fixed_frame, self.robot_frame, Time())
        except TransformException as exc:
            self.get_logger().warning(f'Waiting for robot TF: {exc}', throttle_duration_sec=5.0)
            return
        info = self.map.info
        if (self.map.header.frame_id != self.fixed_frame or info.width == 0 or info.height == 0
                or info.resolution <= 0.0 or len(self.map.data) != info.width * info.height):
            self.get_logger().error('Invalid map for random goal; learning stopped')
            self.training = False
            self.training_phase = TrainingPhase.IDLE
            return
        q = info.origin.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        for _ in range(2000):
            index = self.random.randrange(len(self.map.data))
            if self.map.data[index] < 0 or self.map.data[index] >= 65:
                continue
            x = (index % info.width + 0.5) * info.resolution
            y = (index // info.width + 0.5) * info.resolution
            goal = PoseStamped()
            goal.header.frame_id = self.fixed_frame
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.pose.position.x = info.origin.position.x + math.cos(yaw) * x - math.sin(yaw) * y
            goal.pose.position.y = info.origin.position.y + math.sin(yaw) * x + math.cos(yaw) * y
            goal.pose.orientation.w = 1.0
            if math.hypot(goal.pose.position.x - robot.transform.translation.x,
                          goal.pose.position.y - robot.transform.translation.y) < 0.8:
                continue
            self.training_goal = goal
            self.goal_publisher.publish(goal)
            self.training_phase = TrainingPhase.WAITING_FOR_PLAN
            self.phase_started = time.monotonic()
            self.get_logger().info(f'Random goal: {goal.pose.position.x:.2f}, {goal.pose.position.y:.2f}')
            return
        self.get_logger().error('Cannot find a random free goal; learning stopped')
        self.training = False
        self.training_phase = TrainingPhase.IDLE

    def reset_complete(self, future) -> None:
        exc = future.exception()
        if exc is not None:
            self.get_logger().error(f'Random reset request failed: {exc}')
            self.training = False
            self.training_phase = TrainingPhase.IDLE
            return
        response = future.result()
        if not response.success:
            self.get_logger().error(f'Random reset failed: {response.message}')
            self.training = False
            self.training_phase = TrainingPhase.IDLE
            return
        self.failed_plans = 0
        self.localization_after = self.get_clock().now()
        self.training_phase = TrainingPhase.WAITING_FOR_LOCALIZATION
        self.phase_started = time.monotonic()
        self.amcl_update_client.call_async(Empty.Request())
        self.get_logger().info('Waiting for AMCL after reset')

    def find_head_point(self) -> PoseStamped | None:
        if self.path is None or not self.path.poses:
            self.get_logger().warning('Cannot find head point: no path')
            return None
        end = self.global_to_local(self.path.poses[-1])
        if self.distance(end) <= self.head_radius:
            return end
        for i in range(len(self.path.poses) - 1, 0, -1):
            start = self.global_to_local(self.path.poses[i - 1])
            x, y = start.pose.position.x, start.pose.position.y
            dx = end.pose.position.x - x
            dy = end.pose.position.y - y
            a = dx * dx + dy * dy
            b = 2.0 * (x * dx + y * dy)
            c = x * x + y * y - self.head_radius * self.head_radius
            discriminant = b * b - 4.0 * a * c
            if a > 0.0 and discriminant >= 0.0:
                root = math.sqrt(discriminant)
                for t in ((-b + root) / (2.0 * a), (-b - root) / (2.0 * a)):
                    if 0.0 <= t <= 1.0:
                        point = copy.deepcopy(end)
                        point.pose.position.x = x + t * dx
                        point.pose.position.y = y + t * dy
                        point.pose.position.z = (start.pose.position.z
                                                 + t * (end.pose.position.z - start.pose.position.z))
                        return point
            end = start
        self.get_logger().warning('Cannot find head point: path does not intersect the lookahead circle')
        return None

    def discretize_state(self, angle) -> tuple[State]:
        
        state = State(1)
        for i in range(len(self.state_thresholds)):
            if(angle > self.state_thresholds[i]):
                state = State(i+2)
            else:
                break
        #self.get_logger().info(f"Angle: {angle} State: {state}")
        return (state)

    def choose_action(self, state: State) -> Action:
        rand = self.random.random()
        if(self.training == True and rand <= EPSILON):
            return Action(random.randrange(self.action_count)+1)
        return Action(argmax(self.q_table[state]) + 1)        

    def execute_action(self, action: Action) -> None:
        self.publisher.publish(action_twist[action])
        pass

    # TODO 4: Zaktualizuj Q-tablicę, uwzględniając stan terminalny.
    def update_q_table(self, state: State, action: Action, reward: float,
                       next_state: State, terminal: bool) -> None:
        if(not terminal):
            self.q_table[state][action.value-1] += ALPHA*(reward+GAMMA*max(self.q_table[next_state])-self.q_table[state][action.value-1])
        else:
            self.q_table[state][action.value-1] += ALPHA*(reward-self.q_table[state][action.value-1])
        pass

    # TODO 5 i 6: Zapisz i wczytaj Q-tablicę w tym samym formacie.
    # Brak lub pusty plik oznacza pustą tablicę; niepoprawne wiersze odrzucaj w całości.
    def save_q_table(self, filename: str) -> None:
        #Format
        #n_stanów n_akcji
        #Q akcji dla 1. stanu
        #Q akcji dla 2. stanu itd.
        q_values = []
        for val in self.q_table.values():
            q_values.append(" ".join(map(str,val))+"\n")
            
        with open(filename,"w") as file:
            file.write(f"{self.state_count} {self.action_count}\n")
            file.writelines(q_values)
        pass

    def load_q_table(self, filename: str) -> None:
        with open(filename,"r") as file:
            if(not file):
                self.q_table = None
                self.get_logger().error("Missing file")
                return
            header = file.readline()
            header = list(map(float, header.split()))
            if(self.state_count != header[0] or self.action_count != header[1]):
                self.q_table = None
                self.get_logger().error("Dimensions of saved Q-Table don't match, try resetting the table")
                return
            for i in range(self.state_count):
                line = file.readline()
                q_values = list(map(float, line.split()))
                if(len(q_values) != self.action_count):
                    self.get_logger().error("Wiersz o niepopawnej długości")
                    return
                self.q_table[State(i+1)] = q_values
        pass

    # TODO 7: Jeden krok uczenia. Obsłuż brak punktu trasy i wyjątki TF przed wyborem akcji.
    # Zakończ epizod za pomocą finish_episode("powód"); nie twórz pętli kroków.
    def learning_loop(self) -> None:
        self.episode_steps += 1
        reward = 0
        
        try:
            angle = self.find_head_point()
        except TransformException as exc:
            self.finish_episode("a TF exception was caught in find_head_point()")
            return
        
        if(not angle):
            if(self.previous_state is not None):
                self.update_q_table(self.previous_state,self.previous_action,rewards['Drove Off'],self.previous_state,terminal=True) 
            self.finish_episode("robot drove off the path")
            return
        
        angle = math.degrees(math.atan2(angle.pose.position.y,angle.pose.position.x))
        goal_distance = self.distance(self.global_to_local(self.path.poses[-1]))
        state = self.discretize_state(angle)
        
        if(self.collided):
            if(self.previous_state is not None):
                self.update_q_table(self.previous_state,self.previous_action,rewards['Collision'],state,terminal=True) 
            self.finish_episode("robot crashed")
            return

        if(goal_distance <= self.goal_tolerance):
            if(self.previous_state is not None):
                self.update_q_table(self.previous_state,self.previous_action,rewards['Goal'],state,terminal=True) 
            self.finish_episode("robot reached goal")

        

        if(self.previous_state is not None):
            if(goal_distance < self.previous_distance):
                reward += (self.previous_distance - goal_distance)*rewards['Distance']
            if(abs(self.previous_angle) > abs(angle)):
                reward += (abs(self.previous_angle) - abs(angle))*rewards['Angle']
            self.update_q_table(self.previous_state,self.previous_action,reward,state,terminal=False) 


        action = self.choose_action(state)
        self.execute_action(action)   
        self.previous_state = state
        self.previous_action = action
        self.previous_angle = angle
        self.previous_distance = goal_distance

        
        
    def finish_episode(self, reason: str) -> None:
        if (self.epsilon > EPSILON_MIN):
            self.epsilon = self.epsilon*EPSILON_DECREASE
        self.n_episodes += 1
        self.get_logger().info(
            f'\nEpisode ended: {reason} after {self.episode_steps} steps, {len(self.q_table)} states')
        self.get_logger().info(
            f'Episodes elapsed: {self.n_episodes} Epsilon: {self.epsilon} Alpha: {ALPHA} Gamma: {GAMMA}')
        if(PRINT_BEST_ACTIONS):
            self.get_logger().info(f'Current best actions are:')
            self.best_actions()
        self.clear_path()
        if self.training:
            self.training_phase = TrainingPhase.NEED_RESET
            try:
                self.save_q_table(self.q_file)
            except (OSError, RuntimeError) as exc:
                self.get_logger().error(str(exc))

    def global_to_local(self, point: PoseStamped) -> PoseStamped:
        point = copy.deepcopy(point)
        point.header.stamp.sec = 0
        point.header.stamp.nanosec = 0
        return self.tf_buffer.transform(point, self.robot_frame)

    def stop_moving(self) -> None:
        self.publisher.publish(Twist())

    def clear_path(self) -> None:
        self.path = None
        self.previous_state = None
        self.pose_id = 1
        self.stop_moving()
        self.get_logger().info('Path cleared, waiting for a new path')

    @staticmethod
    def distance(point: PoseStamped) -> float:
        return math.hypot(point.pose.position.x, point.pose.position.y)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PathFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

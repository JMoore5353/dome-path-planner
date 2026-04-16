#!/usr/bin/env python3

import numpy as np
import rclpy
from rclpy.node import Node
from roscopter_msgs.msg import TrajectoryCommand
from roscopter_msgs.msg import State
from std_srvs.srv import Trigger, Empty
from dome_path.hemisphere_trajectory_generator import HemisphereTrajectoryGenerator

class TrajectoryFollowerNode(Node):
    def __init__(self):
        super().__init__('hemisphere_trajectory_node')

        # 1. Declare Parameters
        self.declare_parameters(
            namespace='',
            parameters=[
                ('radius', 10.0),
                ('num_arcs', 6),
                ('v_max', 2.0),
                ('a_max', 5.0),
                ('freq', 100.0),
                ('wp_tol', 2.0),
                ('max_traj_delta', 3.0),
                ('desired_heading', np.inf)
            ]
        )

        # 2. State Variables
        self.trajectory = []
        self.current_idx = 0
        self.is_active = False
        self.timer = None

        # 3. Publishers & Services
        self.pub = self.create_publisher(TrajectoryCommand, 'trajectory_command', 10)
        self.state_sub = self.create_subscription(State, 'estimated_state', self.state_clb, 10)
        self.state = None
        self.initial_state = None
        self.reached_first_waypoint = False
        self.achieved_takeoff = False
        self.takeoff_pos_hold = 2.0
        
        self.srv_generate = self.create_service(Trigger, 'generate_trajectory', self.handle_generate)
        self.srv_resume = self.create_service(Empty, 'resume_trajectory', self.handle_resume)
        self.srv_pause = self.create_service(Empty, 'pause_trajectory', self.handle_pause)
        self.srv_restart = self.create_service(Empty, 'restart_trajectory', self.handle_restart)
        self.srv_stop = self.create_service(Empty, 'stop_trajectory', self.handle_stop)
        self.srv_start = self.create_service(Empty, 'start_trajectory', self.handle_start)

        self.get_logger().info("Trajectory Node Initialized. Call /generate_trajectory to start.")

    def state_clb(self, msg):
        if self.initial_state is None:
            self.initial_state = msg
        self.state = msg

    def handle_generate(self, request, response):
        try:
            # Refresh parameters in case they changed
            r = self.get_parameter('radius').value
            n = self.get_parameter('num_arcs').value
            v = self.get_parameter('v_max').value
            a = self.get_parameter('a_max').value
            f = self.get_parameter('freq').value

            gen = HemisphereTrajectoryGenerator(r, n, v, a, f)
            self.trajectory = gen.generate_trajectory()
            self.current_idx = 0
            
            # Start or Reset Timer
            if self.timer is not None:
                self.timer.cancel()
            
            period = 1.0 / f
            self.timer = self.create_timer(period, self.publish_setpoint)
            
            response.success = True
            response.message = f"Generated {len(self.trajectory)} points."
        except Exception as e:
            response.success = False
            response.message = str(e)
        return response

    def handle_start(self, request, response):
        self.is_active = True
        self.get_logger().info("Trajectory started.")
        return response

    def handle_resume(self, request, response):
        self.is_active = True
        self.get_logger().info("Trajectory resumed.")
        return response

    def handle_pause(self, request, response):
        self.is_active = False
        self.get_logger().info("Trajectory Paused.")
        return response

    def handle_restart(self, request, response):
        self.current_idx = 0
        self.is_active = True
        self.get_logger().info("Trajectory Restarted.")
        return response

    def handle_stop(self, request, response):
        self.is_active = False
        self.current_idx = 0
        if self.timer:
            self.timer.cancel()
        self.get_logger().info("Trajectory Stopped and Timer Killed.")
        return response

    def saturate_command(self, msg):
        state = np.array([self.state.p_n, self.state.p_e, self.state.p_d], dtype=np.float32)
        error = msg.position - state
        err_unit = error / np.linalg.norm(error)
        max_magnitude = self.get_parameter("max_traj_delta").value
        msg.position = error if np.linalg.norm(error) < max_magnitude else err_unit*max_magnitude
        return msg

    def publish_takeoff_cmd(self):
        msg = TrajectoryCommand()
        msg.position = np.array([self.initial_state.p_n, self.initial_state.p_e, -3.0], dtype=np.float32)
        msg.velocity = np.zeros((3), dtype=np.float32)
        msg.acceleration = np.zeros((3), dtype=np.float32)
        msg.psi = self.initial_state.psi
        msg.psi_dot = 0.0
        msg.psi_dot_dot = 0.0
        msg = self.saturate_command(msg)
        self.pub.publish(msg)
        return msg

    def did_reach_wp(self, target_wp):
        pos = np.array([self.state.p_n, self.state.p_e, self.state.p_d])
        return np.linalg.norm(target_wp.position - pos) < self.get_parameter("wp_tol").value

    def publish_setpoint(self):
        if not self.is_active or self.current_idx >= len(self.trajectory):
            return

        if not self.achieved_takeoff:
            takeoff_msg = self.publish_takeoff_cmd()
            self.achieved_takeoff = self.did_reach_wp(takeoff_msg)
            return

        data = self.trajectory[self.current_idx]

        msg = TrajectoryCommand()
        msg.position = data['pos'].tolist()
        msg.velocity = data['vel'].tolist()
        msg.acceleration = data['acc'].tolist()

        tol = 1e3
        if (np.abs(self.get_parameter("desired_heading").value) <= np.pi + tol):
            msg.psi = self.get_parameter("desired_heading").value
            msg.psi_dot = 0.0
        else:
            msg.psi = data['psi']
            msg.psi_dot = data['psi_dot']
        msg.psi_dot_dot = 0.0
        msg = self.saturate_command(msg)

        self.pub.publish(msg)

        if not self.reached_first_waypoint:
            self.reached_first_waypoint = self.did_reach_wp(msg)
            self.get_logger().info(f"Reached initial waypoint? {self.reached_first_waypoint}", throttle_duration_sec=1.0)
        else:
            self.get_logger().info(f"Reached initial waypoint? {self.reached_first_waypoint}. Commencing dome path", once=True)
            self.current_idx += 1

def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryFollowerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

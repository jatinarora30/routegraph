"""Execute a planned graph route with Nav2 NavigateThroughPoses."""

import json
from enum import Enum

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


class ExecutionState(str, Enum):
    IDLE = 'IDLE'
    NAVIGATING = 'NAVIGATING'
    PAUSED = 'PAUSED'
    COMPLETED = 'COMPLETED'
    FAILED = 'FAILED'


class RouteExecutor(Node):
    """State machine controlling one Nav2 NavigateThroughPoses goal at a time."""

    def __init__(self):
        super().__init__('route_executor')
        self.declare_parameter('max_retries', 1)
        self.max_retries = int(self.get_parameter('max_retries').value)

        latched_qos = QoSProfile(depth=1)
        latched_qos.reliability = ReliabilityPolicy.RELIABLE
        latched_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(Path, 'route', self.route_callback, latched_qos)
        self.create_subscription(String, 'route_node_names', self.names_callback, latched_qos)
        self.feedback_publisher = self.create_publisher(
            String, 'route_execution/feedback', latched_qos)

        self.create_service(Trigger, 'route_execution/start', self.start_callback)
        self.create_service(SetBool, 'route_execution/set_paused', self.pause_callback)
        self.create_service(Trigger, 'route_execution/cancel', self.cancel_callback)
        self.nav_client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')

        self.route = None
        self.node_names = []
        self.state = ExecutionState.IDLE
        self.current_index = 0
        self.active_start_index = 0
        self.active_pose_count = 0
        self.retry_count = 0
        self.goal_handle = None
        self.goal_generation = 0
        self.publish_feedback('Waiting for a route on /route')

    def route_callback(self, route):
        if not route.poses:
            return
        if self.state in (ExecutionState.NAVIGATING, ExecutionState.PAUSED):
            self.get_logger().warning('Ignoring a new route while execution is active')
            return
        self.route = route
        self.current_index = 0
        self.retry_count = 0
        self.state = ExecutionState.IDLE
        self.publish_feedback(f'Received route with {len(route.poses)} waypoints')

    def names_callback(self, message):
        self.node_names = [name for name in message.data.split(',') if name]

    def start_callback(self, _request, response):
        if self.route is None or not self.route.poses:
            response.success = False
            response.message = 'No route available; call /compute_route first'
        elif self.state in (ExecutionState.NAVIGATING, ExecutionState.PAUSED):
            response.success = False
            response.message = f'Execution is already {self.state.value}'
        elif not self.nav_client.server_is_ready():
            response.success = False
            response.message = 'Nav2 navigate_through_poses action is not ready'
        else:
            self.current_index = 0
            self.retry_count = 0
            self.state = ExecutionState.NAVIGATING
            self.send_remaining_goal()
            response.success = True
            response.message = 'Route execution started'
        self.publish_feedback(response.message)
        return response

    def pause_callback(self, request, response):
        if request.data:
            if self.state != ExecutionState.NAVIGATING:
                response.success = False
                response.message = 'Pause requires NAVIGATING state'
            else:
                self.state = ExecutionState.PAUSED
                self.goal_generation += 1
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
                response.success = True
                response.message = 'Route execution paused'
        else:
            if self.state != ExecutionState.PAUSED:
                response.success = False
                response.message = 'Resume requires PAUSED state'
            elif not self.nav_client.server_is_ready():
                response.success = False
                response.message = 'Nav2 navigate_through_poses action is not ready'
            else:
                self.state = ExecutionState.NAVIGATING
                self.send_remaining_goal()
                response.success = True
                response.message = 'Route execution resumed'
        self.publish_feedback(response.message)
        return response

    def cancel_callback(self, _request, response):
        if self.state not in (ExecutionState.NAVIGATING, ExecutionState.PAUSED):
            response.success = False
            response.message = 'No active execution to cancel'
        else:
            self.goal_generation += 1
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.goal_handle = None
            self.state = ExecutionState.IDLE
            response.success = True
            response.message = 'Route execution cancelled'
        self.publish_feedback(response.message)
        return response

    def send_remaining_goal(self):
        if self.current_index >= len(self.route.poses):
            self.state = ExecutionState.COMPLETED
            self.publish_feedback('All waypoints completed')
            return
        goal = NavigateThroughPoses.Goal()
        goal.poses = self.route.poses[self.current_index:]
        self.active_start_index = self.current_index
        self.active_pose_count = len(goal.poses)
        self.goal_generation += 1
        generation = self.goal_generation
        future = self.nav_client.send_goal_async(
            goal, feedback_callback=lambda msg: self.navigation_feedback(msg, generation))
        future.add_done_callback(lambda done: self.goal_response(done, generation))
        self.publish_feedback('Sending remaining waypoints to Nav2')

    def goal_response(self, future, generation):
        if generation != self.goal_generation:
            return
        try:
            goal_handle = future.result()
        except Exception as error:  # rclpy future propagates transport errors here
            self.handle_failure(f'Failed to send Nav2 goal: {error}', generation)
            return
        if not goal_handle.accepted:
            self.handle_failure('Nav2 rejected the route goal', generation)
            return
        self.goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda done: self.navigation_result(done, generation))
        self.publish_feedback('Nav2 accepted the route goal')

    def navigation_feedback(self, message, generation):
        if generation != self.goal_generation or self.state != ExecutionState.NAVIGATING:
            return
        feedback = message.feedback
        completed_in_goal = max(0, self.active_pose_count - feedback.number_of_poses_remaining)
        self.current_index = min(
            self.active_start_index + completed_in_goal, len(self.route.poses) - 1)
        self.publish_feedback(
            'Navigating', feedback.distance_remaining, feedback.number_of_recoveries)

    def navigation_result(self, future, generation):
        if generation != self.goal_generation:
            return
        self.goal_handle = None
        try:
            wrapped_result = future.result()
        except Exception as error:
            self.handle_failure(f'Nav2 result error: {error}', generation)
            return
        if wrapped_result.status == GoalStatus.STATUS_SUCCEEDED:
            self.current_index = len(self.route.poses) - 1
            self.state = ExecutionState.COMPLETED
            self.publish_feedback('Route completed successfully')
        elif self.state == ExecutionState.NAVIGATING:
            self.handle_failure(
                f'Nav2 finished with goal status {wrapped_result.status}', generation)

    def handle_failure(self, message, generation):
        if generation != self.goal_generation or self.state != ExecutionState.NAVIGATING:
            return
        if self.retry_count < self.max_retries:
            self.retry_count += 1
            self.get_logger().warning(f'{message}; retry {self.retry_count}/{self.max_retries}')
            self.send_remaining_goal()
        else:
            self.state = ExecutionState.FAILED
            self.get_logger().error(message)
            self.publish_feedback(message)

    def publish_feedback(self, message, distance_remaining=None, recoveries=None):
        node = self.node_name(self.current_index)
        previous = self.node_name(max(0, self.current_index - 1))
        payload = {
            'state': self.state.value,
            'waypoint_index': self.current_index,
            'waypoint_count': len(self.route.poses) if self.route else 0,
            'current_node': node,
            'current_edge': None if self.current_index == 0 else f'{previous}->{node}',
            'retry_count': self.retry_count,
            'message': message,
        }
        if distance_remaining is not None:
            payload['distance_remaining'] = round(float(distance_remaining), 3)
        if recoveries is not None:
            payload['nav2_recoveries'] = int(recoveries)
        self.feedback_publisher.publish(String(data=json.dumps(payload)))

    def node_name(self, index):
        if 0 <= index < len(self.node_names):
            return self.node_names[index]
        return f'waypoint_{index}'


def main(args=None):
    rclpy.init(args=args)
    node = RouteExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

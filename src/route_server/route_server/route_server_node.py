"""ROS node exposing weighted graph planning through nav_msgs/GetPlan."""

import math

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from nav_msgs.srv import GetPlan
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from route_server.graph import RouteGraph


class RouteServerNode(Node):
    def __init__(self):
        super().__init__('route_server')
        default_graph = get_package_share_directory('route_server') + '/config/route_graph.yaml'
        graph_file = self.declare_parameter('graph_file', default_graph).value
        self.graph = RouteGraph.from_yaml(graph_file)

        transient_qos = QoSProfile(depth=1)
        transient_qos.reliability = ReliabilityPolicy.RELIABLE
        transient_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.path_publisher = self.create_publisher(Path, 'route', transient_qos)
        self.names_publisher = self.create_publisher(String, 'route_node_names', transient_qos)
        self.marker_publisher = self.create_publisher(MarkerArray, 'route_graph', transient_qos)
        self.service = self.create_service(GetPlan, 'compute_route', self.compute_route)
        self.publish_graph()
        # Republish for visualization clients whose QoS is volatile or which start
        # concurrently with this node. Markers reuse namespace/id, so this updates
        # the existing graph rather than accumulating duplicate markers.
        self.graph_timer = self.create_timer(1.0, self.publish_graph)
        self.get_logger().info(
            f'Loaded {len(self.graph.nodes)} nodes in frame {self.graph.frame_id!r}; '
            'service is /compute_route')

    def make_pose(self, name: str, stamp) -> PoseStamped:
        node = self.graph.nodes[name]
        pose = PoseStamped()
        pose.header.frame_id = self.graph.frame_id
        pose.header.stamp = stamp
        pose.pose.position.x = node.x
        pose.pose.position.y = node.y
        pose.pose.orientation.z = math.sin(node.yaw / 2.0)
        pose.pose.orientation.w = math.cos(node.yaw / 2.0)
        return pose

    def compute_route(self, request, response):
        frames = {f for f in (request.start.header.frame_id, request.goal.header.frame_id) if f}
        if any(frame != self.graph.frame_id for frame in frames):
            self.get_logger().error(
                f'Request must use graph frame {self.graph.frame_id!r}; received {sorted(frames)}')
            response.plan = Path()
            return response

        result = self.graph.plan_between_points(
            request.start.pose.position.x, request.start.pose.position.y,
            request.goal.pose.position.x, request.goal.pose.position.y)
        stamp = self.get_clock().now().to_msg()
        path = Path()
        path.header.frame_id = self.graph.frame_id
        path.header.stamp = stamp
        if result is None:
            self.get_logger().warning('No mutually reachable start and goal nodes')
        else:
            names, cost = result
            path.poses = [self.make_pose(name, stamp) for name in names]
            self.names_publisher.publish(String(data=','.join(names)))
            self.get_logger().info(f'Route: {" -> ".join(names)} (graph cost {cost:.2f})')
        response.plan = path
        self.path_publisher.publish(path)
        return response

    def publish_graph(self):
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()

        nodes_marker = Marker()
        nodes_marker.header.frame_id = self.graph.frame_id
        nodes_marker.header.stamp = stamp
        nodes_marker.ns = 'nodes'
        nodes_marker.id = 0
        nodes_marker.type = Marker.SPHERE_LIST
        nodes_marker.action = Marker.ADD
        nodes_marker.pose.orientation.w = 1.0
        nodes_marker.scale.x = nodes_marker.scale.y = nodes_marker.scale.z = 0.22
        nodes_marker.color.r, nodes_marker.color.g = 0.1, 0.8
        nodes_marker.color.b, nodes_marker.color.a = 1.0, 1.0
        for node in self.graph.nodes.values():
            nodes_marker.points.append(Point(x=node.x, y=node.y, z=0.08))
        markers.markers.append(nodes_marker)

        edge_marker = Marker()
        edge_marker.header = nodes_marker.header
        edge_marker.ns = 'edges'
        edge_marker.id = 0
        edge_marker.type = Marker.LINE_LIST
        edge_marker.action = Marker.ADD
        edge_marker.pose.orientation.w = 1.0
        edge_marker.scale.x = 0.06
        edge_marker.color.r, edge_marker.color.g = 0.2, 0.7
        edge_marker.color.b, edge_marker.color.a = 0.3, 0.85
        seen = set()
        for source, outgoing in self.graph.adjacency.items():
            for target, _ in outgoing:
                key = tuple(sorted((source, target)))
                if key in seen:
                    continue
                seen.add(key)
                a, b = self.graph.nodes[source], self.graph.nodes[target]
                edge_marker.points.extend([
                    Point(x=a.x, y=a.y, z=0.03), Point(x=b.x, y=b.y, z=0.03)])
        markers.markers.append(edge_marker)

        for marker_id, node in enumerate(self.graph.nodes.values(), start=1):
            label = Marker()
            label.header = nodes_marker.header
            label.ns = 'labels'
            label.id = marker_id
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position = Point(x=node.x, y=node.y, z=0.35)
            label.pose.orientation.w = 1.0
            label.scale.z = 0.22
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = node.name
            markers.markers.append(label)
        self.marker_publisher.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = RouteServerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

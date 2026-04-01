import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy

# Visualizes end-effector trajectory in RViz using forward kinematics


class PathLaser(Node):
    """ROS 2 node that publishes end-effector path as Marker line strips.
    
    Subscribes to /joint_states, computes FK locally, and publishes red lines
    showing the path traced by the gripper tip when within drawing height bounds.
    """
    def __init__(self):
        super().__init__('path_laser')
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        
        # Subscribe to real/sim joint states
        self.sub = self.create_subscription(
            JointState, '/joint_states', self.joint_cb, qos)
        
        # Publish visualization markers to RViz
        self.pub = self.create_publisher(Marker, '/ee_path_marker6', 10)

        # Track strokes (continuous segments while gripper is drawing)
        self.strokes = []
        self.current_stroke = []
        self.drawing = False
        self.published_stroke_lengths = {}  # cache to only update changed strokes

        self.timer = self.create_timer(0.05, self.publish_marker)

    def fk_tip(self, t1, t2, t3, t4, t5):
        """Compute gripper tip position from 5 joint angles using transformation matrices."""
        def rpy(tx, ty, tz, roll, pitch, yaw):
            cr, sr = np.cos(roll), np.sin(roll)
            cp, sp = np.cos(pitch), np.sin(pitch)
            cy, sy = np.cos(yaw), np.sin(yaw)
            T = np.eye(4)
            T[:3,:3] = np.array([
                [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                [-sp,   cp*sr,            cp*cr]
            ])
            T[:3,3] = [tx, ty, tz]
            return T

        def rotz(q):
            return rpy(0, 0, 0, 0, 0, q)

        PI = np.pi
        T = rpy(0, 0, 0, 0, 0, PI)
        T = T @ rpy(0, -0.0452, 0.0165, 0, 0, 0)     @ rotz(t1)
        T = T @ rpy(0, -0.0306, 0.1025, 0, -PI/2, 0) @ rotz(t2)
        T = T @ rpy(0.11257, -0.028, 0, 0, 0, 0)      @ rotz(t3)
        T = T @ rpy(0.0052, -0.1349, 0, 0, 0, PI/2)   @ rotz(t4)
        T = T @ rpy(-0.0601, 0, 0, 0, -PI/2, 0)       @ rotz(t5)
        T = T @ rpy(0, 0, 0.075, 0, 0, 0)
        return T[:3, 3]

    def joint_cb(self, msg):
        """Update path based on current joint state. Record points when drawing height is active."""
        try:
            t1, t2, t3, t4, t5 = msg.position[:5]
            p = self.fk_tip(t1, t2, t3, t4, t5)

            # Only record points within drawing height bounds
            z_min, z_max = 0.79, 0.85

            if z_min <= p[2] <= z_max:
                point = Point()
                point.x = float(p[0])
                point.y = float(p[1])
                point.z = float(p[2])

                if not self.drawing:
                    # Start new stroke
                    self.current_stroke = []
                    self.strokes.append(self.current_stroke)
                    self.drawing = True

                self.current_stroke.append(point)

            else:
                # Outside bounds — end current stroke
                self.drawing = False

        except Exception as e:
            self.get_logger().warn(str(e))

    def publish_marker(self):
        """Publish each stroke as red line marker. Only update strokes that have grown."""
        for i, stroke in enumerate(self.strokes):
            current_len = len(stroke)
            last_len = self.published_stroke_lengths.get(i, 0)

            # Skip if stroke hasn't grown (already published)
            if current_len < 2 or current_len == last_len:
                continue

            marker = Marker()
            marker.header.frame_id = 'world'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "ee_path"
            marker.id = i
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.005
            
            # Red color for end-effector path
            marker.color.r = 1.0
            marker.color.g = 0.1
            marker.color.b = 0.1
            marker.color.a = 1.0
            
            marker.points = list(stroke)
            self.pub.publish(marker)

            self.published_stroke_lengths[i] = current_len


def main():
    """Start the path laser visualization node."""
    rclpy.init()
    node = PathLaser()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
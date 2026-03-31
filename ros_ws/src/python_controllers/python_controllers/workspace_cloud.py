# lerobot/scripts/workspace_cloud.py
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
import numpy as np
import struct

class WorkspacePublisher(Node):
    def __init__(self):
        super().__init__('workspace_publisher')
        self.pub = self.create_publisher(PointCloud2, '/workspace_cloud', 10)
        self.timer = self.create_timer(2.0, self.publish_once)
        self.cloud = self.build_cloud()

    def fk_tip(self, t1, t2, t3, t4, t5):
        def rpy(tx, ty, tz, roll, pitch, yaw):
            cr, sr = np.cos(roll), np.sin(roll)
            cp, sp = np.cos(pitch), np.sin(pitch)
            cy, sy = np.cos(yaw), np.sin(yaw)
            T = np.eye(4)
            T[:3,:3] = np.array([
                [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                [-sp,   cp*sr,            cp*cr           ]
            ])
            T[:3,3] = [tx, ty, tz]
            return T

        def rotz(q):
            return rpy(0,0,0, 0,0,q)

        PI = np.pi
        T = rpy(0,0,0, 0,0,PI)
        T = T @ rpy(0,-0.0452,0.0165, 0,0,0)       @ rotz(t1)
        T = T @ rpy(0,-0.0306,0.1025, 0,-PI/2,0)   @ rotz(t2)
        T = T @ rpy(0.11257,-0.028,0, 0,0,0)        @ rotz(t3)
        T = T @ rpy(0.0052,-0.1349,0, 0,0,PI/2)     @ rotz(t4)
        T = T @ rpy(-0.0601,0,0, 0,-PI/2,0)         @ rotz(t5)
        T = T @ rpy(0,0,0.075, 0,0,0)
        return T[:3,3]

    def build_cloud(self):
        self.get_logger().info('Sampling workspace...')
        N = 40000
        PI = np.pi
        lims = [(-2,2), (-1.57,1.57), (-1.58,1.58), (-1.57,1.57), (-PI,PI)]
        #lims = [(-np.pi, np.pi)] * 5
        pts = []
        for _ in range(N):
            angles = [np.random.uniform(lo, hi) for lo, hi in lims]
            pts.append(self.fk_tip(*angles))
        self.get_logger().info(f'Done. {len(pts)} points.')
        return np.array(pts, dtype=np.float32)

    def publish_once(self):
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        pts = self.cloud

        # Pack RGBA into a single float (RViz expects this)
        r, g, b, a = 100, 150, 255, 80  # blue-ish, a=80 out of 255 (~30% opacity)

        rgba = struct.pack('BBBB', b, g, r, a)  # note: BGR order
        rgba_float = struct.unpack('f', rgba)[0]

        data = []
        for p in pts:
            data.append(struct.pack('ffff', p[0], p[1], p[2], rgba_float))

        msg.height = 1
        msg.width = len(pts)
        msg.fields = [
            PointField(name='x',    offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name='y',    offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name='z',    offset=8,  datatype=PointField.FLOAT32, count=1),
            PointField(name='rgba', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = 16 * len(pts)
        msg.is_dense = True
        msg.data = b''.join(data)
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = WorkspacePublisher()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
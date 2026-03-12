import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Header
import tf2_ros
from geometry_msgs.msg import TransformStamped
import numpy as np
import socket
import struct
import threading
import math

# ── config ────────────────────────────────────────────────
AI_DECK_IP    = "192.168.4.1"
AI_DECK_PORT  = 5000
MY_PORT       = 5001
MAP_SIZE      = 200
MAP_RES       = 0.05          # metres per cell
MAP_ORIGIN    = 100           # grid cell that maps to world (0,0)
CPX_F_MAP     = 10
CPX_F_POSE    = 11
SENTINEL      = 255
# ──────────────────────────────────────────────────────────

class CfMapperNode(Node):

    def __init__(self):
        super().__init__('cf_mapper')

        # publishers
        self.map_pub  = self.create_publisher(OccupancyGrid, '/cf/map',       10)
        self.pose_pub = self.create_publisher(PoseStamped,   '/cf/pose',      10)
        self.tf_br    = tf2_ros.TransformBroadcaster(self)

        # grid state — store your raw log-odds values
        self.grid = np.zeros((MAP_SIZE, MAP_SIZE), dtype=np.int8)
        self.pose = (0.0, 0.0, 0.0)  # x, y, yaw

        # UDP socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", MY_PORT))
        self.sock.settimeout(3.0)

        # register with ESP32
        self.sock.sendto(b"FER", (AI_DECK_IP, AI_DECK_PORT))
        self.get_logger().info("Sent FER — waiting for map data...")

        # UDP runs in background thread — ROS2 spin runs in main thread
        self.udp_thread = threading.Thread(target=self._udp_loop, daemon=True)
        self.udp_thread.start()

    # ── UDP receive loop ───────────────────────────────────

    def _udp_loop(self):
        while rclpy.ok():
            try:
                data, _ = self.sock.recvfrom(4096)
                # print("test")
            except socket.timeout:
                self.get_logger().warn("UDP timeout — resending FER")
                self.sock.sendto(b"FER", (AI_DECK_IP, AI_DECK_PORT))
                continue

            if len(data) < 4:
                continue

            fn      = data[3]       # CPX function ID byte
            payload = data[4:]      # everything after CPX header

            if fn == CPX_F_MAP:
                self._handle_map_packet(payload)

            elif fn == CPX_F_POSE:
                self._handle_pose_packet(payload)

    def _handle_map_packet(self, payload):
        if len(payload) < 3:
            return

        # chunk layout: uint16 chunk_index, uint8 row, int8 data[200]
        row = payload[2]

        if row == SENTINEL:
            # delta complete — publish the map
            self._publish_map()
            return

        if len(payload) < 3 + MAP_SIZE:
            return

        # unpack 200 signed bytes starting at offset 3
        row_data = struct.unpack_from(f"<{MAP_SIZE}b", payload, 3)
        self.grid[row, :] = row_data

    def _handle_pose_packet(self, payload):
        if len(payload) < 28:
            return

        # 7 floats: pose_x, pose_y, pose_yaw, dist_f, dist_b, dist_l, dist_r
        vals = struct.unpack_from("<7f", payload, 0)
        self.pose = (vals[0], vals[1], vals[2])
        self._publish_pose()

    # ── ROS2 publishers ────────────────────────────────────

    def _publish_map(self):
        msg             = OccupancyGrid()
        msg.header      = Header()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"

        msg.info.resolution = MAP_RES
        msg.info.width      = MAP_SIZE
        msg.info.height     = MAP_SIZE

        # world position of cell (0,0) — bottom-left corner of grid
        msg.info.origin.position.x = -MAP_ORIGIN * MAP_RES   # -5.0m
        msg.info.origin.position.y = -MAP_ORIGIN * MAP_RES   # -5.0m
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0

        # remap log-odds → ROS2 convention
        # ROS2: -1 = unknown, 0 = free, 100 = occupied
        ros_grid = np.full((MAP_SIZE, MAP_SIZE), -1, dtype=np.int8)
        ros_grid[self.grid < 0]  = 0     # free cells
        ros_grid[self.grid > 0]  = 100   # occupied cells
        # cells == 0 stay as -1 (unknown)

        msg.data = ros_grid.flatten().tolist()
        self.map_pub.publish(msg)

    def _publish_pose(self):
        px, py, pyaw = self.pose
        now = self.get_clock().now().to_msg()

        # PoseStamped for RViz2 arrow marker
        pose_msg = PoseStamped()
        pose_msg.header.stamp    = now
        pose_msg.header.frame_id = "map"
        pose_msg.pose.position.x = px
        pose_msg.pose.position.y = py
        pose_msg.pose.position.z = 0.0
        pose_msg.pose.orientation.z = math.sin(pyaw / 2.0)
        pose_msg.pose.orientation.w = math.cos(pyaw / 2.0)
        self.pose_pub.publish(pose_msg)

        # TF transform — lets RViz2 show the drone frame axes
        t = TransformStamped()
        t.header.stamp    = now
        t.header.frame_id = "map"
        t.child_frame_id  = "drone"
        t.transform.translation.x = px
        t.transform.translation.y = py
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(pyaw / 2.0)
        t.transform.rotation.w = math.cos(pyaw / 2.0)
        self.tf_br.sendTransform(t)


def main():
    rclpy.init()
    node = CfMapperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
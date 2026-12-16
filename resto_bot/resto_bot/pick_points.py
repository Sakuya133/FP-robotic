#!/usr/bin/env python3
# ambil koordinat meja dari RViz: klik "Publish Point", node cetak baris buat tables.yaml.
# /clicked_point cuma punya posisi, jadi yaw selalu 0.0 (atur manual kalau perlu).

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped


class PickPoints(Node):

    def __init__(self):
        super().__init__('pick_points')
        self._next_id = 1  # nomor meja berikutnya, naik tiap klik
        self.create_subscription(PointStamped, '/clicked_point', self._on_point, 10)
        self.get_logger().info(
            'pick_points siap. Di RViz pakai "Publish Point" lalu klik lokasi meja.')

    def _on_point(self, msg):
        x = msg.point.x
        y = msg.point.y
        # indent 2 spasi biar pas di bawah "tables:"
        line = f'  {self._next_id}: {{x: {x:.2f}, y: {y:.2f}, yaw: 0.0}}'
        self.get_logger().info(
            f'titik meja #{self._next_id} (frame={msg.header.frame_id}) -> salin baris di bawah:')
        print(line, flush=True)
        self._next_id += 1


def main(args=None):
    rclpy.init(args=args)
    node = PickPoints()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Helper ambil koordinat meja dari RViz (ticket #8).

Cara pakai:
  1. Jalankan node ini.
  2. Di RViz, klik tombol "Publish Point" (toolbar atas), lalu klik lokasi
     meja di atas peta.
  3. Node mencetak satu baris siap-tempel untuk tables.yaml, mis:
        3: {x: 1.25, y: -0.80, yaw: 0.0}
     Salin baris itu ke dalam blok 'tables:' di config/tables_dummy.yaml.

Catatan: tombol "Publish Point" RViz mengirim /clicked_point (PointStamped)
yang hanya berisi posisi, tanpa orientasi, jadi yaw selalu 0.0 (silakan
sesuaikan manual kalau meja perlu robot menghadap arah tertentu).
"""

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
        # Baris dengan indentasi 2 spasi supaya pas di bawah "tables:".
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

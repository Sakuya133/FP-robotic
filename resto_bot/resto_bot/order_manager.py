#!/usr/bin/env python3
"""Order manager robot pelayan restoran (FP Robotika ITS - ticket #3).

Tugas node ini:
- Terima pesanan di topic /order (contoh data: "3,5,1") -> jadi satu batch.
- Simpan batch di antrean (deque), proses satu per satu.
- Jalankan state machine: IDLE -> LOADING -> DELIVERING -> SERVING -> ... -> RETURNING -> IDLE.
- Publish status robot (JSON) ke /robot_status setiap ganti state dan rutin 1 Hz.
- Navigasi lewat abstraksi kecil: DUMMY (timer) atau Nav2 (BasicNavigator).

Sengaja dibuat sederhana dan mudah dibaca untuk keperluan demo.
"""

import json
import math
from collections import deque

import rclpy
import yaml
from rclpy.node import Node
from std_msgs.msg import String

from rclpy.executors import SingleThreadedExecutor


# =====================================================================
# BAGIAN 1: Abstraksi navigasi
# ---------------------------------------------------------------------
# Dua implementasi dengan "antarmuka" yang sama supaya state machine
# tidak perlu tahu apakah sedang pakai dummy atau Nav2 sungguhan:
#   - go_to(x, y, yaw) : mulai jalan ke tujuan
#   - is_done()        : True kalau sudah selesai bergerak
#   - succeeded()      : True kalau tiba dengan sukses
# =====================================================================

class DummyNavigator:
    """Navigasi palsu untuk tes tanpa Gazebo/Nav2.

    "Sampai tujuan" dianggap terjadi setelah 'travel_time' detik berlalu.
    """

    def __init__(self, node, travel_time):
        self._node = node
        self._travel_time = travel_time
        self._start = None  # waktu mulai perjalanan (detik)

    def go_to(self, x, y, yaw):
        # Catat waktu mulai; tujuan dianggap tercapai setelah travel_time.
        self._start = self._node.get_clock().now().nanoseconds / 1e9
        self._node.get_logger().info(
            f'[DUMMY] menuju ({x:.2f}, {y:.2f}) ~{self._travel_time:.1f}s')

    def is_done(self):
        if self._start is None:
            return False
        now = self._node.get_clock().now().nanoseconds / 1e9
        return (now - self._start) >= self._travel_time

    def succeeded(self):
        # Dummy selalu sukses.
        return True


class Nav2Navigator:
    """Navigasi sungguhan memakai nav2_simple_commander BasicNavigator.

    CATATAN POLA EXECUTOR (penting, sering ditanya saat demo):
    BasicNavigator itu sendiri sebuah rclpy.Node yang terpisah dari
    order_manager. Supaya tidak ada "spin dua node yang bentrok":
      - order_manager di-spin oleh rclpy.spin(node) di main() (satu-satunya
        node di executor utama).
      - BasicNavigator TIDAK PERNAH ditambahkan ke executor itu. Ia men-spin
        node-nya SENDIRI di dalam method-nya (goToPose/isTaskComplete pakai
        spin_until_future_complete dengan timeout pendek pada node-nya sendiri).
    Jadi saat tick() memanggil is_done(), yang di-spin sebentar adalah node
    BasicNavigator, bukan order_manager. Begitu is_done() balik, executor
    utama lanjut lagi -> subscription /order & timer tetap jalan. Aman, tanpa
    thread tambahan, dan tidak ada error "node sudah ada di executor lain".
    """

    def __init__(self, node, kitchen):
        # Import di dalam __init__ supaya node tetap jalan saat use_nav2=false
        # walaupun nav2_simple_commander belum terpasang.
        from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
        self._node = node
        self._TaskResult = TaskResult
        self._nav = BasicNavigator()       # Node terpisah; spin-nya diurus sendiri
        self._goal_accepted = True         # status penerimaan goal terakhir

        # setInitialPose: beri tahu AMCL "robot mulai di dapur (0,0 di frame map)".
        # Tanpa ini AMCL belum tahu posisi robot -> Nav2 tidak akan aktif/akurat.
        node.get_logger().info('[NAV2] setInitialPose di kitchen, menunggu Nav2 aktif...')
        self._nav.setInitialPose(self._make_pose(kitchen['x'], kitchen['y'], kitchen['yaw']))
        self._nav.waitUntilNav2Active()    # blok sampai lifecycle Nav2 siap
        node.get_logger().info('[NAV2] Nav2 aktif, siap menerima goal')

    def _make_pose(self, x, y, yaw):
        # Bangun PoseStamped di frame "map". yaw -> quaternion (z,w).
        from geometry_msgs.msg import PoseStamped
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self._node.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        return pose

    def go_to(self, x, y, yaw):
        self._node.get_logger().info(f'[NAV2] goToPose -> ({x:.2f}, {y:.2f}, yaw={yaw:.2f})')
        # goToPose() balik True kalau goal diterima server. Kalau ditolak,
        # tandai supaya state machine langsung menganggapnya gagal & skip.
        self._goal_accepted = self._nav.goToPose(self._make_pose(x, y, yaw))
        if not self._goal_accepted:
            self._node.get_logger().warn('[NAV2] goal ditolak oleh server')

    def is_done(self):
        # Goal ditolak -> langsung dianggap selesai (nanti succeeded()=False).
        if not self._goal_accepted:
            return True
        # isTaskComplete() men-spin node BasicNavigator sebentar (lihat catatan
        # pola executor di docstring), jadi tidak bentrok dengan executor utama.
        return self._nav.isTaskComplete()

    def succeeded(self):
        if not self._goal_accepted:
            return False
        return self._nav.getResult() == self._TaskResult.SUCCEEDED


# =====================================================================
# BAGIAN 2: Node utama
# =====================================================================

class OrderManager(Node):

    def __init__(self):
        super().__init__('order_manager')

        # --- Parameter (bisa di-override lewat launch / CLI) ---
        self.declare_parameter('tables_file', '')      # path YAML koordinat
        self.declare_parameter('mode', 'fifo')         # fifo | optimal (optimal=TODO)
        self.declare_parameter('load_time', 3.0)       # lama menunggu di dapur
        self.declare_parameter('serve_time', 3.0)      # lama menyajikan di meja
        self.declare_parameter('use_nav2', False)      # pakai Nav2 atau dummy
        self.declare_parameter('travel_time', 3.0)     # durasi perjalanan dummy

        self.tables_file = self.get_parameter('tables_file').value
        self.mode = self.get_parameter('mode').value
        self.load_time = self.get_parameter('load_time').value
        self.serve_time = self.get_parameter('serve_time').value
        self.use_nav2 = self.get_parameter('use_nav2').value
        self.travel_time = self.get_parameter('travel_time').value

        # --- Muat koordinat dapur + meja dari YAML ---
        self.kitchen, self.tables = self._load_tables(self.tables_file)

        # --- Antrean batch & variabel state machine ---
        self.queue = deque()        # antrean batch, tiap elemen = list int
        self.state = 'IDLE'
        self.current_batch = None   # batch yang sedang diproses
        self.route = []             # urutan meja hasil plan() untuk batch ini
        self.route_index = 0        # posisi di route
        self.current_table = None   # meja yang sedang dilayani
        self.wait_start = None      # penanda waktu mulai (LOADING/SERVING)

        # --- Navigator sesuai parameter ---
        if self.use_nav2:
            self.nav = Nav2Navigator(self, self.kitchen)
        else:
            self.nav = DummyNavigator(self, self.travel_time)

        # --- Subscriber & publisher ---
        self.create_subscription(String, '/order', self._on_order, 10)
        self.status_pub = self.create_publisher(String, '/robot_status', 10)

        # --- Timer: tick() cepat untuk state machine, 1 Hz untuk status rutin ---
        self.create_timer(0.1, self.tick)              # 10 Hz
        self.create_timer(1.0, self._publish_status)   # 1 Hz rutin

        self.get_logger().info(
            f'order_manager siap | mode={self.mode} use_nav2={self.use_nav2} '
            f'| {len(self.tables)} meja termuat')

    # -----------------------------------------------------------------
    # BAGIAN 3: Muat YAML koordinat
    # -----------------------------------------------------------------
    def _load_tables(self, path):
        """Baca tables_file. Kalau gagal, kembalikan dapur default + meja kosong."""
        kitchen = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        tables = {}
        if not path:
            self.get_logger().warn('tables_file kosong, pakai dapur default (0,0) tanpa meja')
            return kitchen, tables
        try:
            with open(path, 'r') as f:
                data = yaml.safe_load(f) or {}
            kitchen = data.get('kitchen', kitchen)
            # Paksa kunci meja jadi int supaya cocok dengan hasil parse pesanan.
            tables = {int(k): v for k, v in (data.get('tables', {}) or {}).items()}
            self.get_logger().info(f'tables_file dimuat: {path}')
        except Exception as e:  # file tidak ada / format salah -> jangan crash
            self.get_logger().error(f'gagal baca tables_file ({path}): {e}')
        return kitchen, tables

    # -----------------------------------------------------------------
    # BAGIAN 4: Terima & parse pesanan
    # -----------------------------------------------------------------
    def _on_order(self, msg):
        """Callback /order. Parse "3,5,1" jadi satu batch list int lalu antre."""
        raw = msg.data.strip()
        batch = []
        for token in raw.split(','):
            token = token.strip()
            if token == '':
                continue
            # Input invalid (bukan angka) -> warning, lewati token, jangan crash.
            if not token.lstrip('-').isdigit():
                self.get_logger().warn(f'token pesanan invalid: "{token}" (diabaikan)')
                continue
            meja = int(token)
            # Meja tidak terdaftar di tables.yaml -> warning, lewati.
            if meja not in self.tables:
                self.get_logger().warn(f'meja {meja} tidak ada di tables_file (diabaikan)')
                continue
            batch.append(meja)

        if not batch:
            self.get_logger().warn(f'pesanan "{raw}" tidak menghasilkan meja valid, dibuang')
            return

        self.queue.append(batch)
        self.get_logger().info(f'pesanan diterima -> batch {batch} | antrean={list(self.queue)}')

    # -----------------------------------------------------------------
    # BAGIAN 5: Perencanaan urutan (plan)
    # -----------------------------------------------------------------
    def plan(self, batch):
        """Tentukan urutan kunjungan meja dalam satu batch.

        mode 'fifo'    : ikut urutan pesanan apa adanya.
        mode 'optimal' : TODO (mis. nearest-neighbour berdasar jarak dari dapur).
        """
        if self.mode == 'optimal':
            # TODO: urutkan meja supaya jarak tempuh total minimal.
            self.get_logger().warn('mode optimal belum diimplementasi, fallback ke fifo')
        return list(batch)

    # -----------------------------------------------------------------
    # BAGIAN 6: State machine (dipanggil berkala oleh timer)
    # -----------------------------------------------------------------
    def tick(self):
        if self.state == 'IDLE':
            # Ambil batch berikutnya kalau ada.
            if self.queue:
                self.current_batch = self.queue.popleft()
                self.route = self.plan(self.current_batch)
                self.route_index = 0
                self._start_wait()
                self._change_state('LOADING')

        elif self.state == 'LOADING':
            # Tunggu makanan dimuat di dapur.
            if self._wait_done(self.load_time):
                self._go_to_next_table()

        elif self.state == 'DELIVERING':
            # Tunggu robot sampai di meja tujuan.
            if self.nav.is_done():
                if self.nav.succeeded():
                    self._start_wait()
                    self._change_state('SERVING')
                else:
                    # Goal gagal -> warning, skip ke tujuan berikutnya (retry = TODO).
                    self.get_logger().warn(
                        f'navigasi ke meja {self.current_table} gagal, skip')
                    self._advance_route()

        elif self.state == 'SERVING':
            # Tunggu robot selesai menyajikan.
            if self._wait_done(self.serve_time):
                self._advance_route()

        elif self.state == 'RETURNING':
            # Tunggu robot sampai kembali di dapur -> siap batch berikutnya.
            if self.nav.is_done():
                self.current_batch = None
                self.route = []
                self.current_table = None
                self._change_state('IDLE')

    # --- Helper state machine ---

    def _advance_route(self):
        """Lanjut ke meja berikutnya di batch, atau pulang kalau sudah habis."""
        self.route_index += 1
        if self.route_index < len(self.route):
            self._go_to_next_table()
        else:
            # Semua meja di batch selesai -> kembali ke dapur.
            self.current_table = None
            self.nav.go_to(self.kitchen['x'], self.kitchen['y'], self.kitchen['yaw'])
            self._change_state('RETURNING')

    def _go_to_next_table(self):
        """Mulai jalan ke meja pada posisi route_index saat ini."""
        self.current_table = self.route[self.route_index]
        coord = self.tables[self.current_table]
        self.nav.go_to(coord['x'], coord['y'], coord['yaw'])
        self._change_state('DELIVERING')

    def _start_wait(self):
        self.wait_start = self.get_clock().now().nanoseconds / 1e9

    def _wait_done(self, duration):
        now = self.get_clock().now().nanoseconds / 1e9
        return (now - self.wait_start) >= duration

    def _change_state(self, new_state):
        """Pindah state + log + publish status (dipanggil setiap ganti state)."""
        self.get_logger().info(f'{self.state} -> {new_state}'
                               + (f'({self.current_table})' if self.current_table else ''))
        self.state = new_state
        self._publish_status()

    # -----------------------------------------------------------------
    # BAGIAN 7: Publish status (JSON) ke /robot_status
    # -----------------------------------------------------------------
    def _publish_status(self):
        status = {
            'state': self.state,
            'table': self.current_table,
            'batch': self.current_batch,
            'mode': self.mode,
            'route': self.route,
            'queue': list(self.queue),
        }
        msg = String()
        msg.data = json.dumps(status)
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = OrderManager()
    # Executor sendiri, supaya executor global bebas dipakai BasicNavigator
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

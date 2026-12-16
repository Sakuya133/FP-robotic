#!/usr/bin/env python3
"""Order manager robot pelayan restoran (FP Robotika ITS - ticket #3).

Tugas node ini:
- Terima pesanan di topic /order (contoh data: "3,5,1") -> jadi satu batch.
- Simpan batch di antrean (deque), proses satu per satu.
- Jalankan state machine: IDLE -> LOADING -> DELIVERING -> SERVING -> ... -> RETURNING -> IDLE.
  Kalau gagal pulang ke dapur 2x -> GAGAL_PULANG, coba lagi tiap beberapa detik.
- Publish status robot (JSON) ke /robot_status setiap ganti state dan rutin 1 Hz.
- Navigasi lewat abstraksi kecil: DUMMY (timer) atau Nav2 (BasicNavigator).

Fitur tambahan (semua bisa dimatikan lewat parameter):
- mode:=optimal        urutan meja dengan total jarak paling kecil (brute force).
- dynamic_insert:=true pesanan baru disisipkan ke rute yang sedang berjalan,
                       urutan dihitung ulang dengan biaya jarak + umur pesanan.

Sengaja dibuat sederhana dan mudah dibaca untuk keperluan demo.
"""

import json
import math
import os
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from resto_bot.rute import (PetaJarak, ambil_pesanan_untuk_disisipkan, baca_pesanan,
                            baca_tables, hitung_biaya, jarak_lurus, pilih_urutan_terbaik,
                            susun_ulang_rute)

MODE_YANG_DIKENAL = ['fifo', 'optimal']


# =====================================================================
# BAGIAN 1: Abstraksi navigasi
# ---------------------------------------------------------------------
# Dua implementasi dengan "antarmuka" yang sama supaya state machine
# tidak perlu tahu apakah sedang pakai dummy atau Nav2 sungguhan:
#   - go_to(x, y, yaw) : mulai jalan ke tujuan
#   - is_done()        : True kalau sudah selesai bergerak
#   - succeeded()      : True kalau tiba dengan sukses
#   - panjang_jalur()  : panjang jalur Nav2 antar dua titik (dummy: None)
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

    def panjang_jalur(self, titik_a, titik_b):
        # Dummy tidak punya planner -> jarak dihitung dari peta.
        return None


class Nav2Navigator:
    """Navigasi sungguhan memakai nav2_simple_commander BasicNavigator.

    CATATAN POLA EXECUTOR (penting, sering ditanya saat demo):
    BasicNavigator itu sendiri sebuah rclpy.Node yang terpisah dari
    order_manager. Supaya tidak ada "spin dua node yang bentrok":
      - order_manager di-spin oleh executor SENDIRI di main() (satu-satunya
        node di executor itu).
      - BasicNavigator TIDAK PERNAH ditambahkan ke executor itu. Ia men-spin
        node-nya SENDIRI di dalam method-nya (goToPose/isTaskComplete pakai
        spin_until_future_complete dengan timeout pendek pada node-nya sendiri).
    Jadi saat tick() memanggil is_done(), yang di-spin sebentar adalah node
    BasicNavigator, bukan order_manager. Begitu is_done() balik, executor
    utama lanjut lagi -> subscription /order & timer tetap jalan. Aman, tanpa
    thread tambahan, dan tidak ada error "node sudah ada di executor lain".
    """

    def __init__(self, node, kitchen, set_initial_pose=True):
        # Import di dalam __init__ supaya node tetap jalan saat use_nav2=false
        # walaupun nav2_simple_commander belum terpasang.
        from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
        self._node = node
        self._TaskResult = TaskResult
        self._nav = BasicNavigator()       # Node terpisah; spin-nya diurus sendiri
        self._goal_accepted = True         # status penerimaan goal terakhir

        # setInitialPose: beri tahu AMCL "robot mulai di dapur (0,0 di frame map)".
        # Tanpa ini AMCL belum tahu posisi robot -> Nav2 tidak akan aktif/akurat.
        # Kalau order_manager di-restart saat robot TIDAK di dapur, jalankan dengan
        # set_initial_pose:=false supaya posisi AMCL yang sekarang tidak ditimpa.
        if set_initial_pose:
            node.get_logger().info('[NAV2] setInitialPose di kitchen, menunggu Nav2 aktif...')
            self._nav.setInitialPose(
                self._make_pose(kitchen['x'], kitchen['y'], kitchen['yaw']))
        else:
            node.get_logger().info('[NAV2] set_initial_pose=false, pakai posisi AMCL sekarang')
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
        # tandai supaya state machine langsung menganggapnya gagal.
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

    def panjang_jalur(self, titik_a, titik_b):
        """Panjang jalur planner Nav2 dari titik_a ke titik_b (meter), None kalau gagal.

        PENTING: hanya dipanggil saat robot TIDAK sedang menjalankan goal
        (di awal batch atau setelah selesai menyajikan), karena getPath()
        memakai variabel tugas yang sama dengan goToPose() di BasicNavigator.
        """
        try:
            awal = self._make_pose(titik_a['x'], titik_a['y'], titik_a['yaw'])
            tujuan = self._make_pose(titik_b['x'], titik_b['y'], titik_b['yaw'])
            jalur = self._nav.getPath(awal, tujuan, use_start=True)
        except Exception as e:  # planner error -> pakai jarak dari peta
            self._node.get_logger().warn(f'[NAV2] getPath gagal: {e}')
            return None
        if jalur is None or len(jalur.poses) < 2:
            return None

        # jumlahkan jarak antar pose yang berurutan di jalur
        panjang = 0.0
        for i in range(1, len(jalur.poses)):
            p1 = jalur.poses[i - 1].pose.position
            p2 = jalur.poses[i].pose.position
            panjang += math.hypot(p2.x - p1.x, p2.y - p1.y)
        return panjang


# =====================================================================
# BAGIAN 2: Node utama
# =====================================================================

class OrderManager(Node):

    def __init__(self):
        super().__init__('order_manager')

        # --- Parameter (bisa di-override lewat launch / CLI) ---
        self.declare_parameter('tables_file', '')      # path YAML koordinat
        self.declare_parameter('mode', 'fifo')         # fifo | optimal
        self.declare_parameter('load_time', 3.0)       # lama menunggu di dapur
        self.declare_parameter('serve_time', 3.0)      # lama menyajikan di meja
        self.declare_parameter('use_nav2', False)      # pakai Nav2 atau dummy
        self.declare_parameter('travel_time', 3.0)     # durasi perjalanan dummy
        # parameter baru
        self.declare_parameter('set_initial_pose', True)  # false saat restart di luar dapur
        self.declare_parameter('map_file', '')            # peta untuk hitung jarak (BFS)
        self.declare_parameter('keepout_file', '')        # keepout mask (ikut jadi halangan)
        self.declare_parameter('jarak_nav2', True)        # pakai getPath Nav2 untuk jarak
        self.declare_parameter('dynamic_insert', True)    # sisip pesanan baru ke rute berjalan
        self.declare_parameter('lambda_umur', 0.5)        # bobot umur pesanan (meter per detik)
        self.declare_parameter('batas_umur', 120.0)       # detik; lebih tua -> wajib didahulukan
        self.declare_parameter('kecepatan_robot', 0.12)   # m/s, perkiraan untuk hitung umur
        self.declare_parameter('max_meja', 6)             # kapasitas nampan: maks meja per jalan
        self.declare_parameter('jumlah_retry', 1)         # coba ulang navigasi yang gagal
        self.declare_parameter('jeda_coba_pulang', 10.0)  # detik antar percobaan pulang

        self.tables_file = self.get_parameter('tables_file').value
        self.mode = self.get_parameter('mode').value
        self.load_time = self.get_parameter('load_time').value
        self.serve_time = self.get_parameter('serve_time').value
        self.use_nav2 = self.get_parameter('use_nav2').value
        self.travel_time = self.get_parameter('travel_time').value
        self.set_initial_pose = self.get_parameter('set_initial_pose').value
        self.map_file = self.get_parameter('map_file').value
        self.keepout_file = self.get_parameter('keepout_file').value
        self.jarak_nav2 = self.get_parameter('jarak_nav2').value
        self.dynamic_insert = self.get_parameter('dynamic_insert').value
        self.lambda_umur = float(self.get_parameter('lambda_umur').value)
        self.batas_umur = float(self.get_parameter('batas_umur').value)
        self.kecepatan_robot = float(self.get_parameter('kecepatan_robot').value)
        self.max_meja = int(self.get_parameter('max_meja').value)
        self.jumlah_retry = int(self.get_parameter('jumlah_retry').value)
        self.jeda_coba_pulang = float(self.get_parameter('jeda_coba_pulang').value)

        # --- Cek mode: yang tidak dikenal -> error jelas, lalu pakai fifo ---
        if self.mode not in MODE_YANG_DIKENAL:
            self.get_logger().error(
                f'mode "{self.mode}" tidak dikenal (pilihan: fifo | optimal). '
                'PAKAI MODE fifo.')
            self.mode = 'fifo'

        # --- Muat koordinat dapur + meja dari YAML ---
        self.kitchen, self.tables = self._load_tables(self.tables_file)

        # --- Antrean pesanan & variabel state machine ---
        self.queue = deque()        # antrean pesanan: {'meja': [..], 'waktu': t_pesan}
        self.state = 'IDLE'
        self.current_batch = None   # batch yang sedang diproses
        self.route = []             # urutan meja untuk batch ini (bisa bertambah saat sisip)
        self.route_index = 0        # posisi di route
        self.current_table = None   # meja yang sedang dilayani
        self.wait_start = None      # penanda waktu mulai (LOADING/SERVING/GAGAL_PULANG)
        self.percobaan = 0          # sudah berapa kali retry ke tujuan sekarang
        self.waktu_meja = {}        # meja di rute yang belum dilayani -> waktu pesan
        self.inserted = []          # meja yang disisipkan ke batch ini

        # --- Peta untuk menghitung jarak antar meja (mode optimal) ---
        self.cache_jarak = {}
        self.peta = self._load_peta()

        # --- Navigator sesuai parameter ---
        if self.use_nav2:
            self.nav = Nav2Navigator(self, self.kitchen, self.set_initial_pose)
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
            f'dynamic_insert={self.dynamic_insert} | {len(self.tables)} meja termuat')

    # -----------------------------------------------------------------
    # BAGIAN 3: Muat YAML koordinat & peta
    # -----------------------------------------------------------------
    def _load_tables(self, path):
        """Baca tables_file. Kalau gagal, kembalikan dapur default + meja kosong."""
        kitchen = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        tables = {}
        if not path:
            self.get_logger().warn('tables_file kosong, pakai dapur default (0,0) tanpa meja')
            return kitchen, tables
        try:
            kitchen, tables = baca_tables(path)
            self.get_logger().info(f'tables_file dimuat: {path}')
        except Exception as e:  # file tidak ada / format salah -> jangan crash
            self.get_logger().error(f'gagal baca tables_file ({path}): {e}')
        return kitchen, tables

    def _load_peta(self):
        """Muat peta untuk hitung jarak BFS. Gagal -> None (pakai jarak lurus)."""
        # hanya perlu peta kalau mode optimal atau sisip pesanan aktif
        if self.mode != 'optimal' and not self.dynamic_insert:
            return None

        path_peta = self.map_file
        path_keepout = self.keepout_file
        # map_file kosong -> coba peta restoran bawaan package
        if not path_peta:
            try:
                from ament_index_python.packages import get_package_share_directory
                folder = os.path.join(get_package_share_directory('resto_bot'), 'maps')
                path_peta = os.path.join(folder, 'restaurant.yaml')
                if not path_keepout:
                    path_keepout = os.path.join(folder, 'keepout_mask.yaml')
            except Exception:
                path_peta = ''
        if not path_peta or not os.path.isfile(path_peta):
            self.get_logger().warn('peta tidak ditemukan, jarak antar meja = garis lurus')
            return None
        if path_keepout and not os.path.isfile(path_keepout):
            path_keepout = ''

        try:
            peta = PetaJarak(path_peta, path_keepout)
            self.get_logger().info(f'peta untuk hitung jarak dimuat: {path_peta}')
            return peta
        except Exception as e:  # Pillow belum terpasang / file rusak -> jangan crash
            self.get_logger().warn(f'gagal muat peta ({e}), jarak antar meja = garis lurus')
            return None

    # -----------------------------------------------------------------
    # BAGIAN 4: Terima & parse pesanan
    # -----------------------------------------------------------------
    def _on_order(self, msg):
        """Callback /order. Parse "3,5,1" jadi satu batch list int lalu antre."""
        daftar_meja, daftar_peringatan = baca_pesanan(msg.data)
        for peringatan in daftar_peringatan:
            self.get_logger().warn(peringatan)

        # buang meja yang tidak ada di tables.yaml
        batch = []
        for meja in daftar_meja:
            if meja not in self.tables:
                self.get_logger().warn(f'meja {meja} tidak ada di tables_file (diabaikan)')
                continue
            batch.append(meja)

        if not batch:
            self.get_logger().warn(f'pesanan "{msg.data}" tidak menghasilkan meja valid, dibuang')
            return

        self.queue.append({'meja': batch, 'waktu': self._sekarang()})
        self.get_logger().info(f'pesanan diterima -> batch {batch} | antrean={self._isi_antrean()}')

    def _isi_antrean(self):
        """Isi antrean sebagai list of list (untuk log & status)."""
        hasil = []
        for pesanan in self.queue:
            hasil.append(pesanan['meja'])
        return hasil

    # -----------------------------------------------------------------
    # BAGIAN 5: Jarak antar titik & perencanaan urutan (plan)
    # -----------------------------------------------------------------
    def _posisi(self, nama):
        """Koordinat {x, y, yaw} dari 'dapur' atau nomor meja."""
        if nama == 'dapur':
            return self.kitchen
        return self.tables[nama]

    def jarak(self, a, b):
        """Jarak jalan dari titik a ke b ('dapur' atau nomor meja), disimpan di cache.

        Urutan sumber: getPath Nav2 -> BFS di peta -> garis lurus.
        """
        if a == b:
            return 0.0
        if (a, b) in self.cache_jarak:
            return self.cache_jarak[(a, b)]

        titik_a = self._posisi(a)
        titik_b = self._posisi(b)
        nilai = None

        # 1. panjang jalur dari planner Nav2
        if self.use_nav2 and self.jarak_nav2:
            nilai = self.nav.panjang_jalur(titik_a, titik_b)

        # 2. jarak BFS di peta occupancy
        if nilai is None and self.peta is not None:
            nilai = self.peta.jarak((titik_a['x'], titik_a['y']), (titik_b['x'], titik_b['y']))

        # 3. garis lurus
        if nilai is None:
            nilai = jarak_lurus((titik_a['x'], titik_a['y']), (titik_b['x'], titik_b['y']))

        # anggap jarak a->b sama dengan b->a
        self.cache_jarak[(a, b)] = nilai
        self.cache_jarak[(b, a)] = nilai
        return nilai

    def plan(self, batch):
        """Tentukan urutan kunjungan meja dalam satu batch.

        mode 'fifo'    : ikut urutan pesanan apa adanya.
        mode 'optimal' : coba semua urutan, ambil total jarak dapur -> meja -> dapur terkecil.
        """
        if self.mode != 'optimal' or len(batch) <= 1:
            return list(batch)

        # batch terlalu besar untuk brute force (8! = 40320 sudah mulai lambat)
        if len(batch) > 8:
            self.get_logger().warn(f'batch {len(batch)} meja terlalu besar, pakai urutan fifo')
            return list(batch)

        urutan_optimal, jarak_optimal = pilih_urutan_terbaik(batch, self.jarak, 'dapur')
        _, jarak_fifo = hitung_biaya('dapur', batch, self.jarak)
        hemat = jarak_fifo - jarak_optimal
        self.get_logger().info(
            f'[PLAN] fifo {batch} = {jarak_fifo:.2f} m | optimal {urutan_optimal} = '
            f'{jarak_optimal:.2f} m | hemat {hemat:.2f} m')
        return urutan_optimal

    # -----------------------------------------------------------------
    # BAGIAN 6: State machine (dipanggil berkala oleh timer)
    # -----------------------------------------------------------------
    def tick(self):
        if self.state == 'IDLE':
            # Ambil pesanan berikutnya kalau ada.
            if self.queue:
                pesanan = self.queue.popleft()
                self.current_batch = pesanan['meja']
                self.waktu_meja = {}
                for meja in pesanan['meja']:
                    self.waktu_meja[meja] = pesanan['waktu']
                self.inserted = []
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
                elif self.percobaan < self.jumlah_retry:
                    # gagal -> coba sekali lagi ke meja yang sama
                    self.percobaan += 1
                    self.get_logger().warn(
                        f'navigasi ke meja {self.current_table} gagal, '
                        f'coba lagi ({self.percobaan}/{self.jumlah_retry})')
                    coord = self.tables[self.current_table]
                    self.nav.go_to(coord['x'], coord['y'], coord['yaw'])
                else:
                    # masih gagal setelah retry -> lewati meja ini
                    self.get_logger().warn(
                        f'navigasi ke meja {self.current_table} gagal setelah retry, skip')
                    self.waktu_meja.pop(self.current_table, None)
                    self._advance_route()

        elif self.state == 'SERVING':
            # Tunggu robot selesai menyajikan.
            if self._wait_done(self.serve_time):
                self.waktu_meja.pop(self.current_table, None)
                if self.dynamic_insert:
                    self._sisipkan_pesanan_baru()
                self._advance_route()

        elif self.state == 'RETURNING':
            # Tunggu robot sampai kembali di dapur -> siap batch berikutnya.
            if self.nav.is_done():
                if self.nav.succeeded():
                    self.current_batch = None
                    self.route = []
                    self.current_table = None
                    self.inserted = []
                    self._change_state('IDLE')
                elif self.percobaan < self.jumlah_retry:
                    # gagal pulang -> coba sekali lagi
                    self.percobaan += 1
                    self.get_logger().warn(
                        f'gagal pulang ke dapur, coba lagi ({self.percobaan}/{self.jumlah_retry})')
                    self.nav.go_to(self.kitchen['x'], self.kitchen['y'], self.kitchen['yaw'])
                else:
                    # tetap gagal -> JANGAN mulai batch berikutnya sebelum sampai dapur
                    self.get_logger().error(
                        f'GAGAL PULANG ke dapur setelah retry. Batch berikutnya ditahan; '
                        f'coba lagi dalam {self.jeda_coba_pulang:.0f} detik.')
                    self._start_wait()
                    self._change_state('GAGAL_PULANG')

        elif self.state == 'GAGAL_PULANG':
            # Tunggu sebentar (mis. halangan disingkirkan), lalu coba pulang lagi.
            if self._wait_done(self.jeda_coba_pulang):
                self._pulang_ke_dapur()

    # --- Helper state machine ---

    def _advance_route(self):
        """Lanjut ke meja berikutnya di batch, atau pulang kalau sudah habis."""
        self.route_index += 1
        if self.route_index < len(self.route):
            self._go_to_next_table()
        else:
            # Semua meja di batch selesai -> kembali ke dapur.
            self.current_table = None
            self._pulang_ke_dapur()

    def _go_to_next_table(self):
        """Mulai jalan ke meja pada posisi route_index saat ini."""
        self.current_table = self.route[self.route_index]
        self.percobaan = 0
        coord = self.tables[self.current_table]
        self.nav.go_to(coord['x'], coord['y'], coord['yaw'])
        self._change_state('DELIVERING')

    def _pulang_ke_dapur(self):
        """Mulai jalan pulang ke dapur."""
        self.percobaan = 0
        self.nav.go_to(self.kitchen['x'], self.kitchen['y'], self.kitchen['yaw'])
        self._change_state('RETURNING')

    def _sisipkan_pesanan_baru(self):
        """Gabungkan pesanan baru di antrean ke sisa rute yang sedang berjalan."""
        if not self.queue:
            return

        sisa_rute = self.route[self.route_index + 1:]
        jumlah_sudah_dilayani = self.route_index + 1
        meja_baru = ambil_pesanan_untuk_disisipkan(
            sisa_rute, self.queue, self.waktu_meja, self.max_meja, jumlah_sudah_dilayani)
        if not meja_baru:
            return

        # umur pesanan tiap meja yang belum dilayani (detik sejak pesanan masuk)
        sekarang = self._sekarang()
        umur_meja = {}
        for meja in sisa_rute + meja_baru:
            umur_meja[meja] = sekarang - self.waktu_meja[meja]

        # hitung ulang urutan dari posisi robot sekarang (meja yang baru dilayani)
        urutan_baru = susun_ulang_rute(
            sisa_rute, meja_baru, self.current_table, self.mode, self.jarak, umur_meja,
            self.lambda_umur, self.kecepatan_robot, self.serve_time, self.batas_umur)

        self.route = self.route[:self.route_index + 1] + urutan_baru
        self.inserted.extend(meja_baru)
        self.get_logger().info(
            f'[SISIP] meja baru {meja_baru} disisipkan | sisa rute lama {sisa_rute} '
            f'-> {urutan_baru} | antrean={self._isi_antrean()}')

    def _sekarang(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _start_wait(self):
        self.wait_start = self._sekarang()

    def _wait_done(self, duration):
        return (self._sekarang() - self.wait_start) >= duration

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
        sekarang = self._sekarang()

        # umur pesanan meja yang belum dilayani di rute ini
        umur_meja = {}
        for meja in self.waktu_meja:
            umur_meja[str(meja)] = round(sekarang - self.waktu_meja[meja], 1)

        # umur pesanan tertua (di rute atau masih di antrean)
        umur_tertua = 0.0
        for meja in self.waktu_meja:
            umur_tertua = max(umur_tertua, sekarang - self.waktu_meja[meja])
        for pesanan in self.queue:
            umur_tertua = max(umur_tertua, sekarang - pesanan['waktu'])

        status = {
            'state': self.state,
            'table': self.current_table,
            'batch': self.current_batch,
            'mode': self.mode,
            'route': self.route,
            'queue': self._isi_antrean(),
            'inserted': self.inserted,
            'umur_tertua': round(umur_tertua, 1),
            'umur_meja': umur_meja,
        }
        msg = String()
        msg.data = json.dumps(status)
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    # Executor sendiri, supaya executor global bebas dipakai BasicNavigator
    executor = SingleThreadedExecutor()
    try:
        # node dibuat di dalam try: Ctrl+C saat menunggu Nav2 aktif juga keluar bersih
        node = OrderManager()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C -> keluar bersih tanpa traceback
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""metrics_logger.py - catat jarak & waktu per meja dan per batch ke CSV (task #26).

Subscribe:  /robot_status (state machine order_manager), /odom (jarak), /order (t_order).

Keluaran (folder `out_dir`, default ~/resto_metrics):

  <run_name>.csv           SATU BARIS = SATU KUNJUNGAN KE SATU MEJA
      batch     nomor urut batch (1, 2, 3, ...)
      mode      fifo | optimal
      table     nomor meja
      t_order   detik sejak logger mulai, saat pesanan batch ini masuk (/order)
      t_arrive  detik sejak logger mulai, saat robot tiba di meja (DELIVERING -> SERVING)
                KOSONG = meja dilewati (navigasi gagal)
      distance  meter yang ditempuh dari titik sebelumnya (dapur / meja sebelumnya) ke meja ini

  <run_name>_batches.csv   SATU BARIS = SATU BATCH (ringkasan)
      batch, mode, route, n_tables, n_served, n_skipped,
      t_order, t_start, t_done, duration, total_distance
      (route = urutan kunjungan, mis. "3-5-1"; total_distance termasuk perjalanan pulang
       ke dapur; duration = t_done - t_start)

Jarak dihitung dengan menjumlahkan perpindahan antar pesan /odom. Waktu memakai jam node
ini; jalankan dengan use_sim_time:=true supaya mengikuti jam simulasi Gazebo, sehingga data
tidak bergantung seberapa lambat laptop menjalankan simulasi.
/robot_status terbit 1 Hz, jadi t_arrive akurat sekitar +-1 detik.

Pemakaian:
    ros2 run resto_bot metrics_logger --ros-args -p use_sim_time:=true -p run_name:=fifo_run1

Parameter: out_dir (str, '~/resto_metrics'), run_name (str, 'run_<tanggal_jam>').
Kalau <run_name>.csv sudah ada, nama baru diberi akhiran jam (file lama tidak ditimpa).
"""

import csv
import json
import math
import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from resto_bot.rute import baca_pesanan

VISIT_HEADER = ['batch', 'mode', 'table', 't_order', 't_arrive', 'distance']
BATCH_HEADER = ['batch', 'mode', 'route', 'n_tables', 'n_served', 'n_skipped',
                't_order', 't_start', 't_done', 'duration', 'total_distance']

MAX_ODOM_JUMP = 0.5  # m; lompatan sebesar ini dalam satu pesan dianggap reset odom, diabaikan


class MetricsCore:
    """Logika murni (tanpa ROS) supaya mudah diuji. Waktu `t` diberikan oleh pemanggil."""

    def __init__(self, visit_writer, batch_writer, log=print):
        self.visit_writer = visit_writer
        self.batch_writer = batch_writer
        self.log = log
        self.pending_orders = []      # [(t, [int, ...])] dari /order, belum dicocokkan
        self.prev_state = None
        self.active = False           # sedang ada batch berjalan?
        self.batch_id = 0
        self.last_xy = None
        # status batch aktif
        self.mode = ''
        self.route = []
        self.t_order = 0.0
        self.t_start = 0.0
        self.batch_dist = 0.0
        self.seg_dist = 0.0
        self.visit_table = None
        self.visit_open = False
        self.served = 0
        self.skipped = 0
        self.served_tables = set()

    # ---- input ----------------------------------------------------------
    def on_order(self, raw, t):
        # parsing sama dengan order_manager: token salah dilewati, tidak crash
        tokens, _ = baca_pesanan(raw)
        if tokens:
            self.pending_orders.append((t, tokens))

    def on_odom(self, x, y):
        if self.last_xy is not None:
            d = math.hypot(x - self.last_xy[0], y - self.last_xy[1])
            if d < MAX_ODOM_JUMP:
                self.seg_dist += d
                if self.active:
                    self.batch_dist += d
        self.last_xy = (x, y)

    def on_status(self, d, t):
        state = d.get('state')
        table = d.get('table')
        prev = self.prev_state

        if state == 'LOADING' and prev != 'LOADING' and not self.active:
            self._start_batch(d, t)

        if self.active:
            if state == 'DELIVERING':
                # Jangan buka visit baru untuk meja yang sudah dilayani di batch ini.
                # (Di akhir rute kadang muncul satu DELIVERING lagi dengan meja terakhir
                # sebelum RETURNING; tanpa jaga ini meja itu salah dihitung "dilewati".)
                if ((prev != 'DELIVERING' or table != self.visit_table)
                        and table not in self.served_tables):
                    self._close_visit_skipped()
                    self.visit_table = table
                    self.visit_open = True
                    self.seg_dist = 0.0
            elif state == 'SERVING' and self.visit_open:
                # waktu pesan meja ini = waktu tiba - umur pesanan dari order_manager
                # (penting untuk meja yang disisipkan, karena pesanannya bukan pesanan batch)
                t_order_meja = None
                umur_meja = d.get('umur_meja') or {}
                if str(self.visit_table) in umur_meja:
                    t_order_meja = t - float(umur_meja[str(self.visit_table)])
                self._write_visit(self.visit_table, t, self.seg_dist, t_order_meja)
                self.visit_open = False
                self.served += 1
                self.served_tables.add(self.visit_table)
            elif state == 'RETURNING':
                self._close_visit_skipped()
            elif state == 'IDLE':
                self._close_visit_skipped()
                self._end_batch(t)

        self.prev_state = state

    # ---- internal -------------------------------------------------------
    def _match_order_time(self, batch, t_start):
        """Cari waktu pesanan di /order yang cocok dengan batch ini.

        Dipilih pesanan TERBARU yang cocok dan masuk sebelum batch mulai. Kalau ada pesanan
        lama yang tidak pernah sampai ke order_manager (hilang), pesanan basi itu tidak
        akan terpilih. Pesanan yang lebih lama dari yang terpilih dibuang.
        """
        wanted = set(batch)
        found = None
        for i, (t, tokens) in enumerate(self.pending_orders):
            if t <= t_start and [x for x in tokens if x in wanted] == list(batch):
                found = i
        if found is None:
            return None
        t = self.pending_orders[found][0]
        del self.pending_orders[:found + 1]
        return t

    def _start_batch(self, d, t):
        self.batch_id += 1
        self.active = True
        self.mode = d.get('mode') or ''
        orig = d.get('batch') or d.get('route') or []
        self.route = d.get('route') or orig
        self.t_start = t
        matched = self._match_order_time(orig, t)
        self.t_order = matched if matched is not None else t
        self.batch_dist = 0.0
        self.seg_dist = 0.0
        self.visit_table = None
        self.visit_open = False
        self.served = 0
        self.skipped = 0
        self.served_tables = set()   # meja yang sudah dilayani di batch ini
        self.log(f'batch {self.batch_id} mulai | mode={self.mode} | route={self.route}')

    def _write_visit(self, table, t_arrive, dist, t_order=None):
        if t_order is None:
            t_order = self.t_order
        self.visit_writer.writerow([
            self.batch_id, self.mode, table,
            f'{t_order:.2f}',
            '' if t_arrive is None else f'{t_arrive:.2f}',
            f'{dist:.3f}'])

    def _close_visit_skipped(self):
        if self.visit_open:
            self._write_visit(self.visit_table, None, self.seg_dist)
            self.visit_open = False
            self.skipped += 1
            self.log(f'meja {self.visit_table} dilewati (tidak sampai)')

    def _end_batch(self, t):
        self.batch_writer.writerow([
            self.batch_id, self.mode, '-'.join(str(x) for x in self.route),
            len(self.route), self.served, self.skipped,
            f'{self.t_order:.2f}', f'{self.t_start:.2f}', f'{t:.2f}',
            f'{t - self.t_start:.2f}', f'{self.batch_dist:.3f}'])
        self.log(f'batch {self.batch_id} selesai | {t - self.t_start:.1f}s | '
                 f'{self.batch_dist:.2f} m | dilayani {self.served}, dilewati {self.skipped}')
        self.active = False


class MetricsLogger(Node):
    def __init__(self):
        super().__init__('metrics_logger')
        self.declare_parameter('out_dir', '~/resto_metrics')
        self.declare_parameter('run_name', time.strftime('run_%Y%m%d_%H%M%S'))

        out_dir = os.path.expanduser(self.get_parameter('out_dir').value)
        run_name = self.get_parameter('run_name').value
        os.makedirs(out_dir, exist_ok=True)

        # run_name sudah dipakai -> tambahkan jam supaya CSV lama tidak tertimpa
        if os.path.exists(os.path.join(out_dir, f'{run_name}.csv')):
            run_name_baru = run_name + time.strftime('_%Y%m%d_%H%M%S')
            self.get_logger().warn(
                f'{run_name}.csv sudah ada, simpan sebagai {run_name_baru}.csv (tidak ditimpa)')
            run_name = run_name_baru
        self.visit_path = os.path.join(out_dir, f'{run_name}.csv')
        self.batch_path = os.path.join(out_dir, f'{run_name}_batches.csv')

        self._vf = open(self.visit_path, 'w', newline='', encoding='utf-8')
        self._bf = open(self.batch_path, 'w', newline='', encoding='utf-8')
        vw, bw = csv.writer(self._vf), csv.writer(self._bf)
        vw.writerow(VISIT_HEADER)
        bw.writerow(BATCH_HEADER)
        self._vf.flush()
        self._bf.flush()

        self.core = MetricsCore(_FlushWriter(vw, self._vf), _FlushWriter(bw, self._bf),
                                log=self.get_logger().info)
        self._t0 = None

        self.create_subscription(String, '/robot_status', self._on_status, 10)
        self.create_subscription(String, '/order', self._on_order, 10)
        # /odom: best-effort supaya cocok dengan publisher reliable maupun best-effort.
        self.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data)

        self.get_logger().info(f'metrics_logger siap | {self.visit_path} | {self.batch_path}')

    def _now(self):
        """Detik sejak pesan pertama diterima (mengikuti jam node: sim time kalau diaktifkan)."""
        sec = self.get_clock().now().nanoseconds / 1e9
        if self._t0 is None:
            self._t0 = sec
        return sec - self._t0

    def _on_status(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        self.core.on_status(data, self._now())

    def _on_order(self, msg):
        self.core.on_order(msg.data, self._now())

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.core.on_odom(p.x, p.y)

    def close(self):
        if self.core.active:
            print(f'PERINGATAN: batch {self.core.batch_id} belum selesai saat logger berhenti '
                  '(baris meja yang sudah tercapai tetap tersimpan)', flush=True)
        self._vf.close()
        self._bf.close()
        # pakai print: setelah Ctrl+C, logger ROS sudah tidak bisa mengirim ke /rosout
        print(f'tersimpan: {self.visit_path} dan {self.batch_path}', flush=True)


class _FlushWriter:
    """Tulis satu baris lalu flush, supaya data aman walau logger dihentikan paksa."""

    def __init__(self, writer, fh):
        self._w, self._fh = writer, fh

    def writerow(self, row):
        self._w.writerow(row)
        self._fh.flush()


def main(args=None):
    rclpy.init(args=args)
    node = MetricsLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C -> keluar bersih, CSV tetap ditutup di finally
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
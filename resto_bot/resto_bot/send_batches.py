#!/usr/bin/env python3
"""send_batches.py - kirim N batch pesanan ke /order dengan seed tetap (task #27).

Seed yang sama -> daftar batch yang SAMA PERSIS di setiap run, jadi eksperimen
FIFO vs optimal (task #29) membandingkan beban kerja yang identik.

Pemakaian (robot + order_manager harus sudah jalan, mis. lewat bringup.launch.py):

    ros2 run resto_bot send_batches
    ros2 run resto_bot send_batches --ros-args -p seed:=7 -p n_batches:=5

Parameter:
  seed            (int,   42)   seed generator acak
  n_batches       (int,   10)   jumlah batch
  min_size        (int,    3)   minimal meja per batch
  max_size        (int,    5)   maksimal meja per batch
  tables          (str, '1,2,3,4,5,6,7,8')  meja yang boleh dipesan
  wait_idle       (bool, true)  true  = kirim batch berikutnya setelah robot IDLE lagi
                                false = kirim semua dengan jeda `interval` (antrean menumpuk)
  interval        (float, 2.0)  jeda antar batch (detik)
  startup_wait    (float, 60.0) maks. detik menunggu order_manager siap
  batch_timeout   (float, 900.0) maks. detik menunggu satu batch selesai (waktu nyata)
  dry_run         (bool, false) hanya cetak daftar batch, tidak mengirim

Satu batch = beberapa meja berbeda (tanpa duplikat), dikirim sebagai "3,5,1".
Urutan dalam batch penting: FIFO melayani apa adanya, mode optimal boleh menyusun ulang.
"""

import json
import random
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def make_batches(seed, n_batches, min_size, max_size, tables):
    """Hasilkan daftar batch (list of list int). Deterministik untuk seed yang sama."""
    rng = random.Random(seed)
    tables = list(tables)
    max_size = min(max_size, len(tables))
    min_size = min(min_size, max_size)
    batches = []
    for _ in range(n_batches):
        size = rng.randint(min_size, max_size)
        batches.append(rng.sample(tables, size))
    return batches


class BatchSender(Node):
    def __init__(self):
        super().__init__('batch_sender')
        self.declare_parameter('seed', 42)
        self.declare_parameter('n_batches', 10)
        self.declare_parameter('min_size', 3)
        self.declare_parameter('max_size', 5)
        self.declare_parameter('tables', '1,2,3,4,5,6,7,8')
        self.declare_parameter('wait_idle', True)
        self.declare_parameter('interval', 2.0)
        self.declare_parameter('startup_wait', 60.0)
        self.declare_parameter('batch_timeout', 900.0)
        self.declare_parameter('dry_run', False)

        self.pub = self.create_publisher(String, '/order', 10)
        self.create_subscription(String, '/robot_status', self._on_status, 10)
        self.state = None       # state terakhir dari /robot_status
        self.queue_len = None   # panjang antrean terakhir

    # ------------------------------------------------------------------
    def _p(self, name):
        return self.get_parameter(name).value

    def _on_status(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        self.state = data.get('state')
        self.queue_len = len(data.get('queue') or [])

    def _busy(self):
        """Robot sibuk = sedang di state selain IDLE, atau masih ada antrean."""
        return self.state is not None and (self.state != 'IDLE' or self.queue_len > 0)

    def _idle(self):
        return self.state == 'IDLE' and self.queue_len == 0

    def _spin_until(self, cond, timeout):
        """Spin sampai cond() benar atau waktu (detik nyata) habis. True kalau cond terpenuhi."""
        end = time.monotonic() + timeout
        while rclpy.ok():
            if cond():
                return True
            if time.monotonic() >= end:
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        return False

    def _sleep(self, seconds):
        self._spin_until(lambda: False, seconds)

    # ------------------------------------------------------------------
    def run(self):
        tables = [int(t) for t in str(self._p('tables')).split(',') if t.strip()]
        batches = make_batches(self._p('seed'), self._p('n_batches'),
                               self._p('min_size'), self._p('max_size'), tables)
        total = len(batches)

        self.get_logger().info(
            f'seed={self._p("seed")} | {total} batch | wait_idle={self._p("wait_idle")}')
        for i, b in enumerate(batches, 1):
            self.get_logger().info(f'  batch {i:>2}/{total}: {",".join(map(str, b))}')

        if self._p('dry_run'):
            self.get_logger().info('dry_run=true -> tidak ada yang dikirim')
            return 0

        # 1. Tunggu order_manager siap: ada subscriber di /order DAN status sudah terbit.
        ready = self._spin_until(
            lambda: self.pub.get_subscription_count() > 0 and self.state is not None,
            self._p('startup_wait'))
        if not ready:
            self.get_logger().error(
                'order_manager tidak terdeteksi (tidak ada subscriber /order atau '
                '/robot_status). Nyalakan bringup dulu.')
            return 1

        wait_idle = self._p('wait_idle')

        # 2. Pastikan robot benar-benar idle sebelum mulai (supaya hasil bersih).
        if wait_idle and not self._spin_until(self._idle, self._p('batch_timeout')):
            self.get_logger().error('robot tidak kunjung IDLE sebelum batch pertama')
            return 1

        # 3. Kirim batch satu per satu.
        for i, batch in enumerate(batches, 1):
            msg = String()
            msg.data = ','.join(str(t) for t in batch)
            self.pub.publish(msg)
            self.get_logger().info(f'[{i}/{total}] terkirim: "{msg.data}"')

            if wait_idle:
                # /robot_status terbit 1 Hz: status IDLE yang masih "basi" bisa terbaca
                # tepat setelah publish. Jadi tunggu dulu sampai robot terlihat sibuk,
                # baru tunggu sampai IDLE lagi.
                if not self._spin_until(self._busy, 15.0):
                    self.get_logger().error(
                        f'batch {i}: robot tidak merespons dalam 15 detik '
                        '(order_manager mati atau meja ditolak?)')
                    return 1
                if not self._spin_until(self._idle, self._p('batch_timeout')):
                    self.get_logger().error(
                        f'batch {i}: tidak selesai dalam {self._p("batch_timeout")} detik, '
                        'berhenti.')
                    return 1
                self.get_logger().info(f'[{i}/{total}] selesai (robot IDLE lagi)')

            if i < total:
                self._sleep(self._p('interval'))

        self.get_logger().info(f'semua {total} batch terkirim')
        return 0


def main(args=None):
    rclpy.init(args=args)
    node = BatchSender()
    code = 1
    try:
        code = node.run()
    except KeyboardInterrupt:
        node.get_logger().warn('dihentikan oleh user')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()

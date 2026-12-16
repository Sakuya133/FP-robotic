#!/usr/bin/env python3
"""Tes order_manager tanpa Gazebo/Nav2.

Navigator diganti NavPalsu yang hasilnya bisa diatur (sukses / gagal),
lalu tick() dipanggil manual. Jalankan:

    cd resto_bot && python3 -m pytest -v test/
"""

import os

import pytest
import rclpy
from std_msgs.msg import String

from resto_bot.order_manager import OrderManager

FOLDER = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TABLES = os.path.join(FOLDER, 'config', 'tables.yaml')
PETA = os.path.join(FOLDER, 'maps', 'restaurant.yaml')
KEEPOUT = os.path.join(FOLDER, 'maps', 'keepout_mask.yaml')


class NavPalsu:
    """Navigator palsu: selalu langsung selesai; hasil diatur lewat daftar 'gagal'."""

    def __init__(self, gagal=None):
        # gagal = list tujuan yang gagal SEKALI per kemunculan, mis. [3, 3, 'dapur']
        self.gagal = list(gagal or [])
        self.riwayat = []       # semua tujuan yang pernah diminta
        self._hasil = True

    def go_to(self, x, y, yaw):
        tujuan = 'dapur' if (x, y) == (0.0, 0.0) else (x, y)
        self.riwayat.append(tujuan)
        self._hasil = True
        if tujuan in self.gagal:
            self.gagal.remove(tujuan)
            self._hasil = False

    def is_done(self):
        return True

    def succeeded(self):
        return self._hasil

    def panjang_jalur(self, a, b):
        return None


@pytest.fixture(scope='module', autouse=True)
def ros():
    # mode sengaja salah ketik: harus jadi fifo dengan log error
    rclpy.init(args=['--ros-args',
                     '-p', f'tables_file:={TABLES}',
                     '-p', f'map_file:={PETA}',
                     '-p', f'keepout_file:={KEEPOUT}',
                     '-p', 'mode:=optimall',
                     '-p', 'load_time:=0.0',
                     '-p', 'serve_time:=0.0',
                     '-p', 'jeda_coba_pulang:=0.0'])
    yield
    rclpy.shutdown()


def buat_node(mode='fifo', dynamic_insert=False, gagal=None):
    node = OrderManager()
    node.mode = mode
    node.dynamic_insert = dynamic_insert
    node.nav = NavPalsu(gagal)
    return node


def posisi_meja(node, meja):
    return (node.tables[meja]['x'], node.tables[meja]['y'])


def jalankan(node, maks_tick=200, berhenti_di_idle=True):
    """Panggil tick() berulang dan catat urutan state."""
    urutan_state = [node.state]
    for _ in range(maks_tick):
        node.tick()
        if node.state != urutan_state[-1]:
            urutan_state.append(node.state)
        if berhenti_di_idle and node.state == 'IDLE' and not node.queue:
            break
    return urutan_state


def pesan(node, teks):
    node._on_order(String(data=teks))


# ---------------------------------------------------------------------
# untuk cek mode salah ketik
def test_mode_tidak_dikenal_jadi_fifo():
    node = OrderManager()
    assert node.mode == 'fifo'
    node.destroy_node()


# untuk cek parsing pesanan tahan banting
def test_parsing_tidak_crash():
    node = buat_node()
    for teks in ['--5', 'abc', '', '3,,5', ' 2 , 1 ', '3,3', '99', '-1', '1.5']:
        pesan(node, teks)
    assert node._isi_antrean() == [[3, 5], [2, 1], [3]]
    node.destroy_node()


# untuk cek alur normal satu batch
def test_alur_normal_fifo():
    node = buat_node()
    pesan(node, '3,5,1')
    urutan_state = jalankan(node)
    assert urutan_state == ['IDLE', 'LOADING', 'DELIVERING', 'SERVING', 'DELIVERING',
                            'SERVING', 'DELIVERING', 'SERVING', 'RETURNING', 'IDLE']
    assert node.nav.riwayat == [posisi_meja(node, 3), posisi_meja(node, 5),
                                posisi_meja(node, 1), 'dapur']
    node.destroy_node()


# untuk cek meja gagal sekali -> retry -> berhasil
def test_meja_gagal_sekali_lalu_retry():
    node = buat_node()
    node.nav = NavPalsu(gagal=[posisi_meja(node, 5)])
    pesan(node, '3,5')
    jalankan(node)
    assert node.nav.riwayat == [posisi_meja(node, 3), posisi_meja(node, 5),
                                posisi_meja(node, 5), 'dapur']
    node.destroy_node()


# untuk cek meja gagal 2x -> dilewati
def test_meja_gagal_dua_kali_dilewati():
    node = buat_node()
    node.nav = NavPalsu(gagal=[posisi_meja(node, 5), posisi_meja(node, 5)])
    pesan(node, '5,3')
    urutan_state = jalankan(node)
    # meja 5 tidak pernah SERVING; langsung lanjut ke meja 3
    assert urutan_state == ['IDLE', 'LOADING', 'DELIVERING', 'SERVING', 'RETURNING', 'IDLE']
    assert node.nav.riwayat == [posisi_meja(node, 5), posisi_meja(node, 5),
                                posisi_meja(node, 3), 'dapur']
    node.destroy_node()


# untuk cek gagal pulang: batch berikutnya ditahan sampai robot di dapur
def test_gagal_pulang_menahan_batch_berikutnya():
    node = buat_node(gagal=['dapur', 'dapur'])
    pesan(node, '3')
    pesan(node, '4')
    urutan_state = jalankan(node, maks_tick=6, berhenti_di_idle=False)
    assert urutan_state[-1] == 'GAGAL_PULANG'
    assert node._isi_antrean() == [[4]]          # batch 2 belum dimulai
    # jeda_coba_pulang = 0 -> langsung coba pulang lagi, kali ini sukses
    urutan_state = jalankan(node)
    assert urutan_state[:3] == ['GAGAL_PULANG', 'RETURNING', 'IDLE']
    assert 'LOADING' in urutan_state             # batch 2 baru dimulai setelah di dapur
    node.destroy_node()


# untuk cek mode optimal tidak lebih jauh dari fifo
def test_optimal_tidak_lebih_jauh_dari_fifo():
    from resto_bot.rute import hitung_biaya
    node = buat_node(mode='optimal')
    for batch in ([2, 1, 6, 3, 8], [2, 5, 4, 1, 7], [5, 2, 7, 3]):
        urutan = node.plan(batch)
        assert sorted(urutan) == sorted(batch)
        _, jarak_fifo = hitung_biaya('dapur', batch, node.jarak)
        _, jarak_optimal = hitung_biaya('dapur', urutan, node.jarak)
        assert jarak_optimal <= jarak_fifo + 1e-9
    # contoh nyata dari peta: optimal jelas lebih pendek
    _, jarak_fifo = hitung_biaya('dapur', [2, 1, 6, 3, 8], node.jarak)
    _, jarak_optimal = hitung_biaya('dapur', node.plan([2, 1, 6, 3, 8]), node.jarak)
    assert jarak_optimal < jarak_fifo - 1.0
    node.destroy_node()


# untuk cek sisip pesanan dinamis
def test_sisip_pesanan_saat_rute_berjalan():
    node = buat_node(mode='optimal', dynamic_insert=True)
    pesan(node, '3,5')
    node.tick()                                    # IDLE -> LOADING
    node.tick()                                    # LOADING -> DELIVERING meja pertama
    pesan(node, '8,5')                             # pesanan baru datang di tengah rute
    jalankan(node)
    # meja 5 dobel -> dilayani sekali; meja 8 ikut dilayani di batch yang sama
    tujuan_meja = [t for t in node.nav.riwayat if t != 'dapur']
    assert sorted(tujuan_meja) == sorted([posisi_meja(node, 3), posisi_meja(node, 5),
                                          posisi_meja(node, 8)])
    assert node.nav.riwayat.count('dapur') == 1    # hanya pulang sekali
    node.destroy_node()


# untuk cek sisip dimatikan: pesanan baru jadi batch sendiri
def test_sisip_dimatikan():
    node = buat_node(mode='optimal', dynamic_insert=False)
    pesan(node, '3,5')
    node.tick()
    node.tick()
    pesan(node, '8')
    jalankan(node)
    assert node.nav.riwayat.count('dapur') == 2    # dua batch -> dua kali pulang
    node.destroy_node()


# untuk cek batas jumlah meja saat sisip
def test_sisip_tidak_melebihi_max_meja():
    node = buat_node(mode='optimal', dynamic_insert=True)
    node.max_meja = 4
    pesan(node, '1,2,3')
    node.tick()
    node.tick()
    pesan(node, '4,5,6')                           # 1 dilayani + 2 sisa + 3 baru = 6 > 4
    node.tick()                                    # DELIVERING -> SERVING
    node.tick()                                    # SERVING selesai -> cek sisip
    assert node.inserted == []
    assert node._isi_antrean() == [[4, 5, 6]]
    node.destroy_node()


# untuk cek kapasitas nampan: meja yang SUDAH dilayani ikut dihitung
def test_sisip_menghitung_meja_yang_sudah_dilayani():
    node = buat_node(mode='fifo', dynamic_insert=True)
    node.max_meja = 4
    pesan(node, '1,2,3')
    node.tick()
    node.tick()                                    # menuju meja 1
    node.tick()                                    # SERVING meja 1
    node.tick()                                    # selesai meja 1 -> menuju meja 2
    node.tick()                                    # SERVING meja 2
    pesan(node, '7,8')                             # 2 dilayani + 1 sisa + 2 baru = 5 > 4
    node.tick()                                    # selesai meja 2 -> cek sisip
    assert node.inserted == []
    assert node._isi_antrean() == [[7, 8]]
    node.destroy_node()

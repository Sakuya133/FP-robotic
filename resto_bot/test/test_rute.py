#!/usr/bin/env python3
"""Tes fungsi rute.py (tanpa ROS)."""

from collections import deque

from resto_bot.rute import (ambil_pesanan_untuk_disisipkan, baca_pesanan, hitung_biaya,
                            make_batches, pilih_urutan_terbaik)


# jarak palsu: titik di garis lurus, dapur di 0
POSISI = {'dapur': 0.0, 1: 1.0, 2: 2.0, 3: 3.0, 4: 10.0}


def jarak_garis(a, b):
    return abs(POSISI[a] - POSISI[b])


# untuk cek parsing pesanan
def test_baca_pesanan():
    assert baca_pesanan('3,5,1')[0] == [3, 5, 1]
    assert baca_pesanan(' 2 , 1 ')[0] == [2, 1]
    assert baca_pesanan('3,,5')[0] == [3, 5]
    assert baca_pesanan('3,3')[0] == [3]
    assert baca_pesanan('--5')[0] == []
    assert baca_pesanan('abc')[0] == []
    assert baca_pesanan('')[0] == []
    assert baca_pesanan('0,-2')[0] == []
    assert baca_pesanan(None)[0] == []


# untuk cek batch acak deterministik (sama dengan send_batches lama)
def test_make_batches_seed_42():
    batches = make_batches(42, 10, 3, 5, range(1, 9))
    assert batches[0] == [2, 1, 6, 3, 8]
    assert batches == make_batches(42, 10, 3, 5, range(1, 9))


# untuk cek brute force memilih rute terpendek
def test_urutan_terbaik_jarak():
    urutan, jarak = pilih_urutan_terbaik([3, 1, 2], jarak_garis)
    assert jarak == 6.0                       # 0 -> 3 -> 0, apa pun urutannya di garis
    _, jarak_fifo = hitung_biaya('dapur', [3, 1, 2], jarak_garis)
    assert jarak <= jarak_fifo


# untuk cek biaya umur: meja yang lama menunggu didahulukan
def test_biaya_umur_mendahulukan_meja_lama():
    umur = {1: 0.0, 4: 100.0}
    # tanpa batas_umur: meja 1 dekat -> dikunjungi dulu (umur sekarang sama saja di semua urutan)
    urutan, _ = pilih_urutan_terbaik([4, 1], jarak_garis, umur_meja=umur,
                                     lambda_umur=0.5, kecepatan=1.0)
    assert urutan == [1, 4]
    # dengan batas_umur, meja 4 (umur 100 >= 60) WAJIB di depan
    urutan, _ = pilih_urutan_terbaik([1, 4], jarak_garis, umur_meja=umur,
                                     lambda_umur=0.0, kecepatan=1.0, batas_umur=60.0)
    assert urutan[0] == 4


# untuk cek ambil pesanan dari antrean saat sisip
def test_ambil_pesanan_untuk_disisipkan():
    antrean = deque([{'meja': [2, 3], 'waktu': 5.0}, {'meja': [4, 1, 2], 'waktu': 9.0}])
    waktu_meja = {3: 7.0}
    meja_baru = ambil_pesanan_untuk_disisipkan([3], antrean, waktu_meja, max_meja=3)
    # pesanan 1: meja 2 baru, meja 3 dobel (waktu lebih lama 5.0 dipakai)
    # pesanan 2: 4 & 1 baru -> total 4 > 3, tidak muat, tetap di antrean
    assert meja_baru == [2]
    assert waktu_meja == {3: 5.0, 2: 5.0}
    assert len(antrean) == 1
    # kapasitas nampan: 2 meja sudah dilayani + 1 sisa + 1 baru = 4 > 3 -> tidak muat
    antrean = deque([{'meja': [2], 'waktu': 5.0}])
    assert ambil_pesanan_untuk_disisipkan([3], antrean, {3: 7.0}, 3, 2) == []

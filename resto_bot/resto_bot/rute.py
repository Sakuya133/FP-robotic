#!/usr/bin/env python3
# fungsi bantu pesanan & rute. tanpa ROS, dipakai order_manager, metrics_logger,
# send_batches, experiment_offline.

import heapq
import itertools
import math
import os
import random

import yaml


# baca pesanan "3,5,1" -> list meja. token aneh/kosong dilewati, dobel dilayani sekali
def baca_pesanan(teks):
    daftar_meja = []
    daftar_peringatan = []

    # bukan teks -> kosong
    if not isinstance(teks, str):
        daftar_peringatan.append(f'pesanan bukan teks: {teks!r}')
        return daftar_meja, daftar_peringatan

    for token in teks.split(','):
        token = token.strip()

        # token kosong, mis. "3,,5"
        if token == '':
            continue

        # bukan angka ("--5", "abc")
        try:
            nomor_meja = int(token)
        except ValueError:
            daftar_peringatan.append(f'token pesanan invalid: "{token}" (diabaikan)')
            continue

        # harus positif
        if nomor_meja <= 0:
            daftar_peringatan.append(f'nomor meja harus positif: "{token}" (diabaikan)')
            continue

        # dobel -> sekali saja
        if nomor_meja in daftar_meja:
            daftar_peringatan.append(f'meja {nomor_meja} dobel di satu pesanan, dilayani sekali')
            continue

        daftar_meja.append(nomor_meja)

    return daftar_meja, daftar_peringatan


# buat batch acak, sama untuk seed yang sama
def make_batches(seed, n_batches, min_size, max_size, tables):
    rng = random.Random(seed)
    tables = list(tables)
    max_size = min(max_size, len(tables))
    min_size = min(min_size, max_size)
    batches = []
    for _ in range(n_batches):
        size = rng.randint(min_size, max_size)
        batches.append(rng.sample(tables, size))
    return batches


# baca tables.yaml -> (kitchen, {nomor: {x,y,yaw}})
def baca_tables(path):
    with open(path, 'r') as f:
        data = yaml.safe_load(f) or {}
    kitchen = data.get('kitchen', {'x': 0.0, 'y': 0.0, 'yaw': 0.0})
    tables = {}
    for nomor, posisi in (data.get('tables') or {}).items():
        tables[int(nomor)] = posisi
    return kitchen, tables


# jarak garis lurus (cadangan)
def jarak_lurus(titik_a, titik_b):
    return math.hypot(titik_a[0] - titik_b[0], titik_a[1] - titik_b[1])


# baca peta .yaml + gambar .pgm
def _baca_gambar_peta(path_yaml):
    # import di sini supaya tetap jalan walau Pillow belum ada
    from PIL import Image

    with open(path_yaml, 'r') as f:
        info = yaml.safe_load(f)

    # path gambar relatif ke folder yaml
    path_gambar = info['image']
    if not os.path.isabs(path_gambar):
        path_gambar = os.path.join(os.path.dirname(path_yaml), path_gambar)

    gambar = Image.open(path_gambar).convert('L')
    lebar, tinggi = gambar.size
    piksel = list(gambar.getdata())
    return info, lebar, tinggi, piksel


# hitung jarak jalan di peta pakai Dijkstra (sel 5 cm, dinding diperbesar radius robot)
class PetaJarak:

    def __init__(self, map_yaml, keepout_yaml='', radius_robot=0.20, kotak_tambahan=None):
        info, lebar, tinggi, piksel = _baca_gambar_peta(map_yaml)
        self.lebar = lebar
        self.tinggi = tinggi
        self.resolusi = float(info['resolution'])
        self.origin_x = float(info['origin'][0])
        self.origin_y = float(info['origin'][1])

        # hitam=dinding, abu=belum terpetakan, putih=bebas. dua-duanya tak boleh dilewati
        terblok = []
        belum_terpetakan = []
        for nilai in piksel:
            terblok.append(nilai < 100)
            belum_terpetakan.append(100 <= nilai < 250)

        # area keepout ikut jadi halangan
        if keepout_yaml:
            _, lebar_k, tinggi_k, piksel_k = _baca_gambar_peta(keepout_yaml)
            if lebar_k == lebar and tinggi_k == tinggi:
                for i in range(len(piksel_k)):
                    if piksel_k[i] < 128:
                        terblok[i] = True

        # kotak halangan tambahan (buat cek posisi kotak demo)
        if kotak_tambahan:
            for (x_min, y_min, x_max, y_max) in kotak_tambahan:
                kolom_1, baris_1 = self.ke_sel(x_min, y_min)
                kolom_2, baris_2 = self.ke_sel(x_max, y_max)
                for kolom in range(min(kolom_1, kolom_2), max(kolom_1, kolom_2) + 1):
                    for baris in range(min(baris_1, baris_2), max(baris_1, baris_2) + 1):
                        if 0 <= kolom < lebar and 0 <= baris < tinggi:
                            terblok[baris * lebar + kolom] = True

        # perbesar halangan sebesar radius robot
        radius_sel = int(round(radius_robot / self.resolusi))
        geser_lingkaran = []
        for dx in range(-radius_sel, radius_sel + 1):
            for dy in range(-radius_sel, radius_sel + 1):
                if dx * dx + dy * dy <= radius_sel * radius_sel:
                    geser_lingkaran.append((dx, dy))

        self.boleh_lewat = []
        for indeks in range(lebar * tinggi):
            self.boleh_lewat.append(not terblok[indeks] and not belum_terpetakan[indeks])
        for indeks in range(lebar * tinggi):
            if not terblok[indeks]:
                continue
            kolom = indeks % lebar
            baris = indeks // lebar
            for (dx, dy) in geser_lingkaran:
                k = kolom + dx
                b = baris + dy
                if 0 <= k < lebar and 0 <= b < tinggi:
                    self.boleh_lewat[b * lebar + k] = False

        # cache hasil Dijkstra per sel awal
        self._cache = {}

    # koordinat meter -> (kolom, baris)
    def ke_sel(self, x, y):
        kolom = int((x - self.origin_x) / self.resolusi)
        baris = self.tinggi - 1 - int((y - self.origin_y) / self.resolusi)
        return kolom, baris

    # cek titik boleh ditempati
    def titik_bebas(self, x, y):
        kolom, baris = self.ke_sel(x, y)
        if kolom < 0 or kolom >= self.lebar or baris < 0 or baris >= self.tinggi:
            return False
        return self.boleh_lewat[baris * self.lebar + kolom]

    # Dijkstra dari satu sel ke seluruh peta
    def _dijkstra(self, sel_awal):
        lebar = self.lebar
        tinggi = self.tinggi
        tak_hingga = float('inf')
        jarak = [tak_hingga] * (lebar * tinggi)
        jarak[sel_awal] = 0.0
        antrean = [(0.0, sel_awal)]

        # 8 arah: lurus=1, diagonal=1.41
        tetangga = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                    (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]

        while antrean:
            jarak_sekarang, sel = heapq.heappop(antrean)
            if jarak_sekarang > jarak[sel]:
                continue
            kolom = sel % lebar
            baris = sel // lebar
            for (dx, dy, langkah) in tetangga:
                k = kolom + dx
                b = baris + dy
                if k < 0 or k >= lebar or b < 0 or b >= tinggi:
                    continue
                sel_baru = b * lebar + k
                if not self.boleh_lewat[sel_baru]:
                    continue
                jarak_baru = jarak_sekarang + langkah * self.resolusi
                if jarak_baru < jarak[sel_baru]:
                    jarak[sel_baru] = jarak_baru
                    heapq.heappush(antrean, (jarak_baru, sel_baru))
        return jarak

    # panjang jalan a->b (None kalau buntu)
    def jarak(self, titik_a, titik_b):
        kolom_a, baris_a = self.ke_sel(titik_a[0], titik_a[1])
        kolom_b, baris_b = self.ke_sel(titik_b[0], titik_b[1])

        # di luar peta
        for (kolom, baris) in ((kolom_a, baris_a), (kolom_b, baris_b)):
            if kolom < 0 or kolom >= self.lebar or baris < 0 or baris >= self.tinggi:
                return None

        sel_a = baris_a * self.lebar + kolom_a
        sel_b = baris_b * self.lebar + kolom_b
        if sel_a not in self._cache:
            self._cache[sel_a] = self._dijkstra(sel_a)

        hasil = self._cache[sel_a][sel_b]
        if hasil == float('inf'):
            return None
        return hasil


# biaya satu urutan = jarak_total + lambda_umur * total umur pesanan saat tiba
def hitung_biaya(posisi_awal, urutan_meja, jarak_fn, umur_meja=None, lambda_umur=0.0,
                 kecepatan=0.12, serve_time=0.0):
    jarak_total = 0.0
    waktu_berjalan = 0.0
    total_umur = 0.0
    posisi = posisi_awal

    for meja in urutan_meja:
        # jalan ke meja berikutnya
        jarak_langkah = jarak_fn(posisi, meja)
        jarak_total += jarak_langkah
        waktu_berjalan += jarak_langkah / kecepatan

        # umur pesanan meja ini saat tiba
        if umur_meja is not None:
            umur_saat_dikunjungi = umur_meja[meja] + waktu_berjalan
            total_umur += umur_saat_dikunjungi

        # waktu menyajikan
        waktu_berjalan += serve_time
        posisi = meja

    # pulang ke dapur
    jarak_total += jarak_fn(posisi, 'dapur')

    biaya = jarak_total + lambda_umur * total_umur
    return biaya, jarak_total


# True kalau semua meja_tua ada di depan urutan
def _meja_tua_di_depan(urutan, meja_tua):
    for meja in urutan[:len(meja_tua)]:
        if meja not in meja_tua:
            return False
    return True


# pilih urutan terbaik: coba semua permutasi (<=6 meja = 720), ambil biaya terkecil
def pilih_urutan_terbaik(daftar_meja, jarak_fn, posisi_awal='dapur', umur_meja=None,
                         lambda_umur=0.0, kecepatan=0.12, serve_time=0.0, batas_umur=None):
    # meja yang sudah terlalu lama menunggu -> wajib didahulukan
    meja_tua = []
    if umur_meja is not None and batas_umur is not None:
        for meja in daftar_meja:
            if umur_meja[meja] >= batas_umur:
                meja_tua.append(meja)

    urutan_terbaik = list(daftar_meja)
    biaya_terbaik = None
    jarak_terbaik = None

    # permutasi pertama = urutan asli (FIFO), jadi kalau seri FIFO yang dipakai
    for urutan in itertools.permutations(daftar_meja):
        if not _meja_tua_di_depan(urutan, meja_tua):
            continue
        biaya, jarak_total = hitung_biaya(posisi_awal, urutan, jarak_fn, umur_meja,
                                          lambda_umur, kecepatan, serve_time)
        if biaya_terbaik is None or biaya < biaya_terbaik - 1e-9:
            biaya_terbaik = biaya
            jarak_terbaik = jarak_total
            urutan_terbaik = list(urutan)

    # daftar kosong -> cuma pulang
    if jarak_terbaik is None:
        jarak_terbaik = jarak_fn(posisi_awal, 'dapur')
    return urutan_terbaik, jarak_terbaik


# ambil pesanan baru dari antrean selama muat di nampan (<= max_meja)
def ambil_pesanan_untuk_disisipkan(sisa_rute, antrean, waktu_meja, max_meja,
                                   jumlah_sudah_dilayani=0):
    meja_baru = []
    while antrean:
        pesanan = antrean[0]

        # berapa meja yang benar-benar baru
        jumlah_tambahan = 0
        for meja in pesanan['meja']:
            if meja not in sisa_rute and meja not in meja_baru:
                jumlah_tambahan += 1

        # tidak muat -> berhenti, sisanya tetap di antrean
        total_meja = jumlah_sudah_dilayani + len(sisa_rute) + len(meja_baru) + jumlah_tambahan
        if total_meja > max_meja:
            break

        antrean.popleft()
        for meja in pesanan['meja']:
            if meja in sisa_rute or meja in meja_baru:
                # sudah ada di rute: pakai waktu pesan paling lama
                if pesanan['waktu'] < waktu_meja.get(meja, pesanan['waktu']):
                    waktu_meja[meja] = pesanan['waktu']
            else:
                meja_baru.append(meja)
                waktu_meja[meja] = pesanan['waktu']
    return meja_baru


# gabung meja baru ke sisa rute (fifo: di belakang; optimal: urut ulang)
def susun_ulang_rute(sisa_rute, meja_baru, posisi_sekarang, mode, jarak_fn, umur_meja,
                     lambda_umur, kecepatan, serve_time, batas_umur):
    gabungan = list(sisa_rute) + list(meja_baru)
    if mode != 'optimal':
        return gabungan
    urutan, _ = pilih_urutan_terbaik(gabungan, jarak_fn, posisi_sekarang, umur_meja,
                                     lambda_umur, kecepatan, serve_time, batas_umur)
    return urutan

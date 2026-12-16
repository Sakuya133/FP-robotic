#!/usr/bin/env python3
"""experiment_offline.py - eksperimen FIFO vs optimal dan sisip pesanan, TANPA Gazebo.

PENTING: angka dari skrip ini dihitung dari PETA (maps/restaurant.pgm), bukan dari
robot yang berjalan di Gazebo:
  - jarak  = panjang jalan terpendek di peta (BFS/Dijkstra, robot dijaga 0,20 m dari dinding)
  - waktu  = jarak / kecepatan_robot + waktu muat di dapur + waktu menyajikan
Urutan meja dipilih dengan fungsi yang SAMA dengan order_manager (resto_bot/rute.py).

Bagian A - FIFO vs optimal (sama dengan send_batches default: batch berikutnya dikirim
           setelah robot kembali IDLE). Hasilnya ditulis dalam format CSV metrics_logger,
           jadi bisa langsung dianalisis:
               python3 analyze_experiment.py --fifo <out>/offline_fifo_seed42 \\
                                             --optimal <out>/offline_optimal_seed42
Bagian B - Sisip pesanan dinamis: pesanan datang tiap `interval` detik walau robot masih
           di jalan. Dibandingkan dynamic_insert=false vs true.

Pemakaian:
    python3 experiment_offline.py                    # seed 42, 10 batch
    python3 experiment_offline.py --out folder_hasil
"""

import argparse
import csv
import os
import sys
from collections import deque

FOLDER = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(FOLDER, 'resto_bot'))

from resto_bot.rute import (PetaJarak, ambil_pesanan_untuk_disisipkan, baca_tables,  # noqa: E402
                            make_batches, pilih_urutan_terbaik, susun_ulang_rute)

PETA = os.path.join(FOLDER, 'resto_bot', 'maps', 'restaurant.yaml')
KEEPOUT = os.path.join(FOLDER, 'resto_bot', 'maps', 'keepout_mask.yaml')
TABLES = os.path.join(FOLDER, 'resto_bot', 'config', 'tables.yaml')


# =====================================================================
# Jarak antar titik (dapur / meja) dari peta, disimpan di cache
# =====================================================================

class JarakPeta:
    def __init__(self):
        self.peta = PetaJarak(PETA, KEEPOUT, radius_robot=0.20)
        kitchen, tables = baca_tables(TABLES)
        self.titik = {'dapur': kitchen}
        for nomor, posisi in tables.items():
            self.titik[nomor] = posisi
        self.cache = {}

    # hitung jarak antar dua titik (dipanggil seperti fungsi: jarak(a, b))
    def __call__(self, a, b):
        if a == b:
            return 0.0
        if (a, b) not in self.cache:
            titik_a = self.titik[a]
            titik_b = self.titik[b]
            nilai = self.peta.jarak((titik_a['x'], titik_a['y']), (titik_b['x'], titik_b['y']))
            if nilai is None:
                sys.exit(f'tidak ada jalan dari {a} ke {b} di peta')
            self.cache[(a, b)] = nilai
            self.cache[(b, a)] = nilai
        return self.cache[(a, b)]


# =====================================================================
# Bagian A: FIFO vs optimal, batch dikirim setelah robot IDLE
# =====================================================================

def simulasi_batch(batches, mode, jarak, cfg):
    """Kembalikan (baris_kunjungan, baris_batch) dalam format CSV metrics_logger."""
    baris_kunjungan = []
    baris_batch = []
    t = 0.0
    for nomor_batch, batch in enumerate(batches, 1):
        # pesanan masuk, robot langsung mulai LOADING
        t_order = t
        if mode == 'optimal':
            rute, _ = pilih_urutan_terbaik(batch, jarak, 'dapur')
        else:
            rute = list(batch)
        t += cfg.load

        # antar ke tiap meja
        posisi = 'dapur'
        jarak_batch = 0.0
        for meja in rute:
            jarak_langkah = jarak(posisi, meja)
            jarak_batch += jarak_langkah
            t += jarak_langkah / cfg.kecepatan
            baris_kunjungan.append([nomor_batch, mode, meja, f'{t_order:.2f}', f'{t:.2f}',
                                    f'{jarak_langkah:.3f}'])
            t += cfg.serve
            posisi = meja

        # pulang ke dapur
        jarak_langkah = jarak(posisi, 'dapur')
        jarak_batch += jarak_langkah
        t += jarak_langkah / cfg.kecepatan
        baris_batch.append([nomor_batch, mode, '-'.join(str(m) for m in rute), len(rute),
                            len(rute), 0, f'{t_order:.2f}', f'{t_order:.2f}', f'{t:.2f}',
                            f'{t - t_order:.2f}', f'{jarak_batch:.3f}'])

        # jeda sebelum batch berikutnya (seperti send_batches interval=2)
        t += 2.0
    return baris_kunjungan, baris_batch


def tulis_csv(path, header, baris):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        penulis = csv.writer(f)
        penulis.writerow(header)
        for b in baris:
            penulis.writerow(b)


# =====================================================================
# Bagian B: sisip pesanan dinamis
# =====================================================================

def terima_pesanan(jadwal, indeks, t, antrean):
    """Masukkan semua pesanan yang sudah datang (waktu <= t) ke antrean."""
    while indeks < len(jadwal) and jadwal[indeks][0] <= t:
        waktu_datang, meja = jadwal[indeks]
        antrean.append({'meja': list(meja), 'waktu': waktu_datang})
        indeks += 1
    return indeks


def simulasi_dinamis(batches, interval, mode, dynamic_insert, jarak, cfg):
    """Pesanan ke-i datang di detik i*interval. Logika = state machine order_manager."""
    jadwal = []
    for i, batch in enumerate(batches):
        jadwal.append((i * interval, batch))

    antrean = deque()
    indeks = 0
    t = 0.0
    jarak_total = 0.0
    daftar_tunggu = []
    jumlah_disisip = 0
    jumlah_pulang = 0

    while indeks < len(jadwal) or antrean:
        indeks = terima_pesanan(jadwal, indeks, t, antrean)
        # IDLE tanpa pesanan -> tunggu pesanan berikutnya
        if not antrean:
            t = jadwal[indeks][0]
            continue

        # IDLE -> LOADING: ambil satu pesanan
        pesanan = antrean.popleft()
        waktu_meja = {}
        for meja in pesanan['meja']:
            waktu_meja[meja] = pesanan['waktu']
        if mode == 'optimal':
            rute, _ = pilih_urutan_terbaik(pesanan['meja'], jarak, 'dapur')
        else:
            rute = list(pesanan['meja'])
        t += cfg.load

        # DELIVERING / SERVING
        posisi = 'dapur'
        i = 0
        while i < len(rute):
            meja = rute[i]
            jarak_langkah = jarak(posisi, meja)
            jarak_total += jarak_langkah
            t += jarak_langkah / cfg.kecepatan
            daftar_tunggu.append(t - waktu_meja.pop(meja))
            t += cfg.serve
            posisi = meja

            # selesai SERVING -> cek pesanan baru untuk disisipkan
            indeks = terima_pesanan(jadwal, indeks, t, antrean)
            if dynamic_insert and antrean:
                sisa_rute = rute[i + 1:]
                meja_baru = ambil_pesanan_untuk_disisipkan(sisa_rute, antrean, waktu_meja,
                                                           cfg.max_meja, i + 1)
                if meja_baru:
                    umur_meja = {}
                    for m in sisa_rute + meja_baru:
                        umur_meja[m] = t - waktu_meja[m]
                    urutan_baru = susun_ulang_rute(sisa_rute, meja_baru, posisi, mode, jarak,
                                                   umur_meja, cfg.lambda_umur, cfg.kecepatan,
                                                   cfg.serve, cfg.batas_umur)
                    rute = rute[:i + 1] + urutan_baru
                    jumlah_disisip += len(meja_baru)
            i += 1

        # RETURNING
        jarak_langkah = jarak(posisi, 'dapur')
        jarak_total += jarak_langkah
        t += jarak_langkah / cfg.kecepatan
        jumlah_pulang += 1

    return {
        'jarak_total_m': jarak_total,
        'tunggu_rata2_s': sum(daftar_tunggu) / len(daftar_tunggu),
        'tunggu_maks_s': max(daftar_tunggu),
        'selesai_s': t,
        'meja_dilayani': len(daftar_tunggu),
        'meja_disisip': jumlah_disisip,
        'kali_pulang': jumlah_pulang,
    }


def gambar_dinamis(path, hasil, daftar_interval):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    warna = {'optimal, sisip=false': '#8a8f98', 'optimal, sisip=true': '#2b7de9',
             'fifo, sisip=false': '#c9a227', 'fifo, sisip=true': '#2e9e6b'}
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    for ax, kunci, judul, satuan in (
            (axes[0], 'tunggu_rata2_s', 'Waktu tunggu rata-rata per meja', 'detik'),
            (axes[1], 'jarak_total_m', 'Jarak total 10 pesanan', 'meter')):
        for nama in warna:
            ys = []
            for interval in daftar_interval:
                ys.append(hasil[(nama, interval)][kunci])
            ax.plot(daftar_interval, ys, marker='o', label=nama, color=warna[nama])
        ax.set_xlabel('Jarak waktu antar pesanan (detik)')
        ax.set_ylabel(satuan)
        ax.set_title(judul)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.suptitle('Sisip pesanan dinamis (offline, dari peta)')
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# =====================================================================
def main():
    p = argparse.ArgumentParser(description='Eksperimen offline dari peta restoran.')
    p.add_argument('--out', default=os.path.join(FOLDER, 'docs', 'progress', '2026-12-16',
                                                 'eksperimen'))
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--n', type=int, default=10, help='jumlah batch')
    p.add_argument('--kecepatan', type=float, default=0.12, help='m/s rata-rata robot')
    p.add_argument('--load', type=float, default=3.0, help='detik muat di dapur')
    p.add_argument('--serve', type=float, default=3.0, help='detik menyajikan per meja')
    p.add_argument('--lambda_umur', type=float, default=0.5)
    p.add_argument('--batas_umur', type=float, default=120.0)
    p.add_argument('--max_meja', type=int, default=6)
    cfg = p.parse_args()
    os.makedirs(cfg.out, exist_ok=True)

    jarak = JarakPeta()
    batches = make_batches(cfg.seed, cfg.n, 3, 5, range(1, 9))
    print(f'Peta: {PETA}')
    print(f'seed={cfg.seed} | {cfg.n} batch | kecepatan={cfg.kecepatan} m/s | '
          f'load={cfg.load}s serve={cfg.serve}s')

    # ---------------- Bagian A ----------------
    print('\n=== Bagian A: FIFO vs optimal (batch dikirim setelah robot IDLE)')
    header_kunjungan = ['batch', 'mode', 'table', 't_order', 't_arrive', 'distance']
    header_batch = ['batch', 'mode', 'route', 'n_tables', 'n_served', 'n_skipped',
                    't_order', 't_start', 't_done', 'duration', 'total_distance']
    total = {}
    rute_per_mode = {}
    for mode in ('fifo', 'optimal'):
        kunjungan, ringkas = simulasi_batch(batches, mode, jarak, cfg)
        awalan = os.path.join(cfg.out, f'offline_{mode}_seed{cfg.seed}')
        tulis_csv(awalan + '.csv', header_kunjungan, kunjungan)
        tulis_csv(awalan + '_batches.csv', header_batch, ringkas)
        total[mode] = sum(float(b[10]) for b in ringkas)
        rute_per_mode[mode] = [(b[2], float(b[10])) for b in ringkas]
        print(f'  tersimpan: {awalan}.csv, {awalan}_batches.csv')
    print(f'\n  {"batch":<6}{"rute FIFO":<14}{"jarak":>8}   {"rute optimal":<14}{"jarak":>8}')
    for i in range(len(batches)):
        rf, jf = rute_per_mode['fifo'][i]
        ro, jo = rute_per_mode['optimal'][i]
        print(f'  {i + 1:<6}{rf:<14}{jf:>7.1f}m   {ro:<14}{jo:>7.1f}m')
    hemat = (total['fifo'] - total['optimal']) / total['fifo'] * 100
    print(f'\n  TOTAL jarak FIFO {total["fifo"]:.1f} m | optimal {total["optimal"]:.1f} m '
          f'| hemat {hemat:.1f}%')

    # uji ketahanan: apakah hemat juga terjadi di seed lain?
    daftar_hemat = []
    for seed in range(1, 21):
        b = make_batches(seed, cfg.n, 3, 5, range(1, 9))
        jf = sum(float(x[10]) for x in simulasi_batch(b, 'fifo', jarak, cfg)[1])
        jo = sum(float(x[10]) for x in simulasi_batch(b, 'optimal', jarak, cfg)[1])
        daftar_hemat.append((jf - jo) / jf * 100)
    print(f'  Cek 20 seed lain (1..20): hemat rata-rata {sum(daftar_hemat) / 20:.1f}% '
          f'(min {min(daftar_hemat):.1f}%, maks {max(daftar_hemat):.1f}%)')

    # ---------------- Bagian B ----------------
    print('\n=== Bagian B: sisip pesanan dinamis (pesanan datang tiap N detik)')
    daftar_interval = [30, 60, 90, 120, 180, 240]
    hasil = {}
    baris_csv = []
    for interval in daftar_interval:
        for mode in ('fifo', 'optimal'):
            for sisip in (False, True):
                nama = f'{mode}, sisip={"true" if sisip else "false"}'
                r = simulasi_dinamis(batches, interval, mode, sisip, jarak, cfg)
                hasil[(nama, interval)] = r
                baris_csv.append([interval, mode, str(sisip).lower(),
                                  f'{r["jarak_total_m"]:.1f}', f'{r["tunggu_rata2_s"]:.1f}',
                                  f'{r["tunggu_maks_s"]:.1f}', f'{r["selesai_s"]:.1f}',
                                  r['meja_dilayani'], r['meja_disisip'], r['kali_pulang']])
    path_csv = os.path.join(cfg.out, f'dinamis_seed{cfg.seed}.csv')
    tulis_csv(path_csv, ['interval_s', 'mode', 'dynamic_insert', 'jarak_total_m',
                         'tunggu_rata2_s', 'tunggu_maks_s', 'selesai_s', 'meja_dilayani',
                         'meja_disisip', 'kali_pulang'], baris_csv)

    print(f'  {"interval":>8} {"mode":<8}{"sisip":<7}{"jarak(m)":>9}{"tunggu rata2(s)":>16}'
          f'{"tunggu maks(s)":>15}{"selesai(s)":>11}{"disisip":>8}{"pulang":>7}')
    for b in baris_csv:
        print(f'  {b[0]:>8} {b[1]:<8}{b[2]:<7}{b[3]:>9}{b[4]:>16}{b[5]:>15}{b[6]:>11}'
              f'{b[8]:>8}{b[9]:>7}')

    path_png = os.path.join(cfg.out, f'dinamis_seed{cfg.seed}.png')
    gambar_dinamis(path_png, hasil, daftar_interval)
    print(f'\n  tersimpan: {path_csv}\n  tersimpan: {path_png}')


if __name__ == '__main__':
    main()

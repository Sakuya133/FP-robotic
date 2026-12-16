#!/usr/bin/env python3
"""cek_halangan.py - cek posisi kotak demo di README tidak menutup titik berhenti meja.

Untuk setiap skenario kotak (koordinat WORLD Gazebo, sama dengan perintah spawn di README):
  1. jarak tepi kotak ke titik berhenti dapur & tiap meja (harus >= 0,5 m),
  2. sel peta di titik berhenti masih bebas setelah kotak dipasang,
  3. semua titik masih bisa dijangkau dari dapur (jalan BFS di peta, robot radius 0,20 & 0,25 m),
  4. tambahan jarak jalan karena harus memutar.

Pemakaian (dari folder repo):
    python3 cek_halangan.py
"""

import math
import os
import sys

FOLDER = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(FOLDER, 'resto_bot'))

from resto_bot.rute import PetaJarak, baca_tables  # noqa: E402

PETA = os.path.join(FOLDER, 'resto_bot', 'maps', 'restaurant.yaml')
KEEPOUT = os.path.join(FOLDER, 'resto_bot', 'maps', 'keepout_mask.yaml')
TABLES = os.path.join(FOLDER, 'resto_bot', 'config', 'tables.yaml')

# celah minimum tepi kotak ke titik berhenti (m)
CELAH_MINIMUM = 0.5

# kotak di model obstacle_zigzag (posisi relatif terhadap titik spawn, ukuran x, y)
ZIGZAG = [(0.9825, -1.75, 1.775, 0.50), (-0.72, 0.00, 1.25, 0.50), (0.9825, 1.75, 1.775, 0.50),
          (-1.03, 2.725, 0.50, 1.25), (-1.03, -3.325, 0.50, 1.25), (0.72, 2.625, 0.50, 1.25),
          (0.72, -2.55, 0.50, 1.10)]


# untuk ubah posisi kotak zigzag jadi posisi world
def kotak_zigzag(spawn_x, spawn_y):
    hasil = []
    for (dx, dy, ukuran_x, ukuran_y) in ZIGZAG:
        hasil.append((spawn_x + dx, spawn_y + dy, ukuran_x, ukuran_y))
    return hasil


# skenario = nama -> list kotak (x_world, y_world, ukuran_x, ukuran_y)
SKENARIO = {
    'tanpa halangan': [],
    'zigzag (-1.12, 0.70)': kotak_zigzag(-1.12, 0.70),
    'lorong utama (-1.10, -0.80)': [(-1.10, -0.80, 0.80, 0.80)],
    'lorong Meja 3/5 (-4.30, -1.50)': [(-4.30, -1.50, 0.80, 0.80)],
    'lorong Meja 1/3 (-4.20, 0.80)': [(-4.20, 0.80, 0.80, 0.80)],
    # posisi LAMA di README (untuk perbandingan, sudah diganti)
    'LAMA antara Meja 4 & 6 (-3.35, -1.22)': [(-3.35, -1.22, 0.80, 0.80)],
    'LAMA antara Meja 3 & 4 (-4.58, 0.00)': [(-4.58, 0.00, 0.80, 0.80)],
}


# world Gazebo -> frame map (lihat komentar di config/tables.yaml)
def world_ke_map(x_world, y_world):
    return 1.80 - x_world, -2.40 - y_world


# untuk ubah kotak world jadi persegi (x_min, y_min, x_max, y_max) di frame map
def kotak_ke_map(kotak):
    x_world, y_world, ukuran_x, ukuran_y = kotak
    x_map, y_map = world_ke_map(x_world, y_world)
    return (x_map - ukuran_x / 2, y_map - ukuran_y / 2, x_map + ukuran_x / 2, y_map + ukuran_y / 2)


# hitung jarak tepi persegi ke titik
def jarak_ke_persegi(persegi, x, y):
    x_min, y_min, x_max, y_max = persegi
    dx = max(x_min - x, 0, x - x_max)
    dy = max(y_min - y, 0, y - y_max)
    return math.hypot(dx, dy)


def jarak_dari_dapur(peta, titik):
    dapur = titik['dapur']
    hasil = {}
    for nama, posisi in titik.items():
        hasil[nama] = peta.jarak((dapur['x'], dapur['y']), (posisi['x'], posisi['y']))
    return hasil


def main():
    kitchen, tables = baca_tables(TABLES)
    titik = {'dapur': kitchen}
    for nomor, posisi in tables.items():
        titik[nomor] = posisi

    # jarak normal tanpa kotak, untuk hitung tambahan jarak
    jarak_normal = {}
    for radius in (0.20, 0.25):
        jarak_normal[radius] = jarak_dari_dapur(PetaJarak(PETA, KEEPOUT, radius), titik)

    semua_aman = True
    for nama, daftar_kotak in SKENARIO.items():
        print(f'\n=== {nama}')
        persegi = []
        for kotak in daftar_kotak:
            persegi.append(kotak_ke_map(kotak))

        # 1 & 2: celah ke titik berhenti dan sel peta di titik itu
        peta_tanpa_radius = PetaJarak(PETA, KEEPOUT, 0.0, persegi)
        masalah = []
        celah_terkecil = None
        for nama_titik, posisi in titik.items():
            for p in persegi:
                celah = jarak_ke_persegi(p, posisi['x'], posisi['y'])
                if celah_terkecil is None or celah < celah_terkecil[0]:
                    celah_terkecil = (celah, nama_titik)
                if celah < CELAH_MINIMUM:
                    masalah.append(f'titik {nama_titik} hanya {celah:.2f} m dari kotak')
            if not peta_tanpa_radius.titik_bebas(posisi['x'], posisi['y']):
                masalah.append(f'sel peta di titik {nama_titik} TERTUTUP')
        if celah_terkecil is not None:
            print(f'  celah terkecil: {celah_terkecil[0]:.2f} m (titik {celah_terkecil[1]})')

        # 3 & 4: jangkauan dan tambahan jarak
        for radius in (0.20, 0.25):
            jarak = jarak_dari_dapur(PetaJarak(PETA, KEEPOUT, radius, persegi), titik)
            teks = []
            for nama_titik in titik:
                if nama_titik == 'dapur':
                    continue
                if jarak[nama_titik] is None:
                    teks.append(f'{nama_titik}:TAK TERJANGKAU')
                    masalah.append(f'meja {nama_titik} tak terjangkau (radius {radius})')
                    continue
                tambah = jarak[nama_titik] - jarak_normal[radius][nama_titik]
                teks.append(f'{nama_titik}:{jarak[nama_titik]:.1f}m'
                            + (f'(+{tambah:.1f})' if tambah > 0.2 else ''))
            print(f'  radius {radius:.2f}: ' + '  '.join(teks))

        if masalah:
            print('  HASIL: TIDAK AMAN -> ' + '; '.join(sorted(set(masalah))))
            if not nama.startswith('LAMA'):
                semua_aman = False
        else:
            print('  HASIL: AMAN')

    print('\nSemua skenario di README aman.' if semua_aman else '\nADA skenario README yang tidak aman!')
    return 0 if semua_aman else 1


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
# Buat speed mask untuk Nav2 SpeedFilter: robot melambat di dekat pintu dapur dan
# di sekitar tiap meja (tempat ramai), kecepatan penuh di tempat lain.
#
# Encoding (dipakai bersama costmap_filter_info_server type=1 PERCENT, base=100, multiplier=-1,
# dan speed_mask.yaml mode: scale):
#   piksel PUTIH (255) -> batas kecepatan 100% (penuh)   <- default seluruh peta (fail-safe)
#   piksel ABU  (127)  -> batas kecepatan ~50%           <- zona pelan
# Jadi kalau filter gagal dimuat, robot tetap jalan normal (bukan berhenti).

import math

import yaml
from PIL import Image, ImageDraw

MAP_YAML = 'resto_bot/maps/restaurant.yaml'
TABLES_YAML = 'resto_bot/config/tables.yaml'
OUT_PGM = 'resto_bot/maps/speed_mask.pgm'

ABU_PELAN = 127          # ~50% kecepatan
RADIUS_METER = 0.45      # radius zona pelan di sekitar tiap meja


# baca info peta (resolusi + origin) dan ukuran gambar
with open(MAP_YAML) as f:
    info = yaml.safe_load(f)
resolusi = float(info['resolution'])
origin_x = float(info['origin'][0])
origin_y = float(info['origin'][1])

peta = Image.open('resto_bot/maps/restaurant.pgm').convert('L')
lebar, tinggi = peta.size


# ubah koordinat map (meter) jadi (kolom, baris) piksel
def ke_sel(x, y):
    kolom = int((x - origin_x) / resolusi)
    baris = tinggi - 1 - int((y - origin_y) / resolusi)
    return kolom, baris


# mulai dari putih semua (kecepatan penuh di mana-mana)
mask = Image.new('L', (lebar, tinggi), 255)
draw = ImageDraw.Draw(mask)

radius_sel = int(round(RADIUS_METER / resolusi))

# baca dapur + meja
with open(TABLES_YAML) as f:
    data = yaml.safe_load(f)

# zona pelan: lingkaran abu di sekitar titik berhenti tiap meja
titik_pelan = []
for posisi in (data.get('tables') or {}).values():
    titik_pelan.append((posisi['x'], posisi['y']))

# zona pelan di pintu dapur (antara dapur dan ruang makan) = sekitar titik dapur
dapur = data.get('kitchen', {'x': 0.0, 'y': 0.0})
titik_pelan.append((dapur['x'], dapur['y']))

for (x, y) in titik_pelan:
    kolom, baris = ke_sel(x, y)
    draw.ellipse(
        (kolom - radius_sel, baris - radius_sel, kolom + radius_sel, baris + radius_sel),
        fill=ABU_PELAN)

mask.save(OUT_PGM)
print('Speed mask dibuat:', OUT_PGM)
print('Ukuran:', mask.size, '| radius zona pelan:', radius_sel, 'sel')
print('Putih = 100% kecepatan, Abu (127) = ~50% kecepatan')
print('Jumlah zona pelan (meja + pintu dapur):', len(titik_pelan))

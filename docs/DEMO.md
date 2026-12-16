# Panduan Demo RestoBot

Lembar contek satu halaman untuk demo di depan dosen. Semua perintah sudah diuji.
Urutan aman: **mapping (lewati, peta sudah ada) → bringup → kirim pesanan → munculkan halangan → eksperimen.**

> Setiap terminal baru WAJIB:
> ```bash
> source /opt/ros/jazzy/setup.bash
> source ~/ros2_ws/install/setup.bash     # sesuaikan dengan lokasi workspace
> ```
> `TURTLEBOT3_MODEL` di-set otomatis dari dalam `bringup.launch.py`, jadi tidak perlu export manual.

---

## Alur demo 5 menit (skenario aman)

| Menit | Yang dilakukan | Yang ditunjukkan ke dosen |
| :---: | :--- | :--- |
| 0–1 | `bringup.launch.py` | Gazebo + RViz nyala, robot terlokalisasi di dapur **tanpa klik 2D Pose Estimate** |
| 1–2 | kirim 1 pesanan `"3,5,1"` mode optimal | log `[PLAN] fifo … optimal …`, robot jalan dapur → meja → dapur |
| 2–3 | `ros2 topic echo /robot_status` | field `state`, `route`, `inserted`, `umur_tertua` |
| 3–4 | spawn kotak zigzag di lorong | jalur global **memutar** menghindari kotak |
| 4–5 | buka grafik eksperimen | hemat jarak FIFO vs optimal + manfaat sisip dinamis |

---

## Terminal 1 — Bringup (satu perintah)

```bash
ros2 launch resto_bot bringup.launch.py mode:=optimal
```

Tunggu ±10 detik sampai muncul:

```
[order_manager]: order_manager siap | mode=optimal use_nav2=True ... | 8 meja termuat
```

Itu tandanya **siap menerima pesanan**. Robot sudah terlokalisasi di dapur otomatis
(`order_manager` memanggil `setInitialPose(dapur)` + `waitUntilNav2Active()`), jadi
**tidak perlu klik "2D Pose Estimate"** di RViz.

## Terminal 2 — Kirim pesanan & pantau

```bash
# satu pesanan
ros2 topic pub --once /order std_msgs/msg/String "{data: '3,5,1'}"

# pantau status (biarkan jalan di pojok layar saat demo)
ros2 topic echo /robot_status

# demo "tahan banting": pesanan rusak -> hanya warning, robot tidak mati
ros2 topic pub --once /order std_msgs/msg/String "{data: '--5, abc, 3,,2'}"

# demo sisip dinamis: kirim pesanan kedua SAAT robot masih jalan
ros2 topic pub --once /order std_msgs/msg/String "{data: '7,2'}"
```

## Terminal 3 — Munculkan halangan (pilih salah satu)

**Zigzag (paling jelas untuk demo jalan memutar):**
```bash
ros2 run ros_gz_sim create -name obstacle_zigzag \
  -file "$(ros2 pkg prefix resto_bot)/share/resto_bot/models/obstacle_zigzag/model.sdf" \
  -x -1.12 -y 0.70 -z 0.0
```

**Hapus lagi:**
```bash
gz service -s /world/default/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean \
  --timeout 3000 --req 'name: "obstacle_zigzag" type: MODEL'
```

> Posisi kotak sudah diverifikasi `python3 cek_halangan.py`: tepi kotak ≥ 0,5 m dari setiap
> titik berhenti meja, jadi tidak ada meja yang tertutup, tapi robot tetap harus memutar.

---

## 🔴 Kalau ada yang error saat demo — matikan fiturnya

Semua inovasi dibungkus parameter. Turunkan ke perilaku paling sederhana yang pasti jalan:

| Gejala | Matikan dengan |
| :--- | :--- |
| Mode optimal aneh / lama | `mode:=fifo` |
| Sisip pesanan bikin rute kacau | `dynamic_insert:=false` |
| `getPath()` Nav2 lambat/gagal saat planning | `jarak_nav2:=false` (pakai jarak peta/BFS) |
| Robot nyasar saat restart (tidak di dapur) | `set_initial_pose:=false` |
| Laptop berat / RViz lag | `rviz:=false` atau `headless:=true` |

**Mode paling aman (semua inovasi mati, perilaku dasar):**
```bash
ros2 launch resto_bot bringup.launch.py mode:=fifo dynamic_insert:=false jarak_nav2:=false
```

**Kalau Gazebo/Nav2 benar-benar tidak mau jalan** — tunjukkan bukti tanpa simulator:

```bash
# 1. state machine + optimal + parsing, live tanpa Gazebo (mode dummy)
ros2 run resto_bot order_manager --ros-args -p use_nav2:=false -p mode:=optimal \
  -p tables_file:="$(ros2 pkg prefix resto_bot)/share/resto_bot/config/tables_dummy.yaml"
# di terminal lain: ros2 topic pub --once /order std_msgs/msg/String "{data: '4,1,3,2'}"

# 2. eksperimen angka dari peta
python3 experiment_offline.py --out /tmp/demo_offline

# 3. tes otomatis
cd resto_bot && python3 -m pytest -v test/
```

Bukti tersimpan sudah ada di [`progress/2026-12-17/`](progress/2026-12-17/) dan
[`progress/2026-12-16/`](progress/2026-12-16/) kalau simulator tidak tersedia sama sekali.

---

## Troubleshooting cepat

| Masalah | Sebab & solusi |
| :--- | :--- |
| `order_manager siap` tak kunjung muncul | Nav2 belum aktif; tunggu, atau naikkan `order_delay:=15.0`. |
| Robot diam saja setelah pesanan | Cek `ros2 topic echo /robot_status` → kalau `state: GAGAL_PULANG`, jalan pulang tertutup; hapus kotak halangan. |
| Goal ke satu meja ditolak | Nav2 retry 1× lalu skip meja itu; meja lain tetap dilayani. |
| `KeyError: 'TURTLEBOT3_MODEL'` | Hanya terjadi kalau menjalankan launch bawaan manual; `bringup.launch.py` sudah set sendiri. |
| RViz kosong / peta tak muncul | Pastikan `map_server` aktif: `ros2 lifecycle get /map_server`. |

---

## Satu baris untuk menutup semua

Tekan `Ctrl+C` di terminal bringup. Semua node (termasuk `order_manager`) keluar bersih
tanpa traceback (sudah diuji, lihat `progress/2026-12-17/04_*`).

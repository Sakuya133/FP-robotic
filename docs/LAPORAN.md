# Laporan Proyek Akhir — RestoBot: Robot Pelayan Restoran Otonom

**Mata Kuliah Robotika — Teknik Informatika, Institut Teknologi Sepuluh Nopember (ITS)**

> Draft laporan. Bagian bertanda 🔲 masih perlu dilengkapi manual (screenshot hasil run Gazebo,
> peran tiap anggota). Angka eksperimen diambil dari peta (offline); lihat catatan di Bab 5.

---

## Abstrak

RestoBot adalah simulasi robot pelayan restoran berbasis ROS 2 Jazzy dan Gazebo Harmonic
menggunakan TurtleBot3. Robot menerima pesanan berisi daftar nomor meja, lalu mengantar makanan
dari dapur ke meja-meja tersebut dan kembali, secara otonom menggunakan Nav2 (SLAM untuk pemetaan,
AMCL untuk lokalisasi, serta planner dan controller untuk navigasi). Dua inovasi ditambahkan:
(1) **penjadwalan rute optimal** per batch pesanan dengan pencarian urutan kunjungan jarak-minimum,
dan (2) **penyisipan pesanan dinamis** yang menggabungkan pesanan baru ke rute berjalan dengan
mempertimbangkan umur pesanan. Eksperimen pada peta restoran menunjukkan mode optimal menghemat
rata-rata ~10–13% jarak tempuh, dan penyisipan dinamis menurunkan waktu tunggu rata-rata hingga ~50%
saat restoran ramai.

## 1. Pendahuluan

### 1.1 Latar belakang
Restoran yang ramai membutuhkan pelayanan antar makanan yang cepat dan konsisten. Robot pelayan
otonom dapat membantu mengantar makanan ke meja tanpa menabrak pelanggan atau perabot, sekaligus
mengatur urutan pengantaran agar efisien.

### 1.2 Rumusan masalah
1. Bagaimana robot memetakan dan menavigasi ruang restoran secara otonom?
2. Bagaimana mengatur urutan kunjungan meja agar total jarak tempuh minimum?
3. Bagaimana menangani pesanan yang datang saat robot sedang bertugas?

### 1.3 Tujuan
Membangun simulasi robot pelayan yang: dijalankan dengan satu perintah, menerima pesanan lewat
topic, menavigasi ke meja dan kembali ke dapur, serta menjadwalkan rute secara efisien.

## 2. Tinjauan Sistem

* **Platform:** ROS 2 Jazzy, Gazebo Harmonic (`ros_gz`), TurtleBot3 (Waffle untuk world restoran).
* **Navigasi:** Nav2 — `map_server`, `amcl`, `planner_server` (NavFn), `controller_server` (DWB),
  `bt_navigator`, `behavior_server`, `collision_monitor`, ditambah **KeepoutFilter** (dapur & bar)
  dan **SpeedFilter** (zona pelan di pintu dapur & meja).
* **Pemetaan:** SLAM Toolbox (`online_async`) + teleop, disimpan dengan `map_saver_cli`.
* **Logika pesanan:** node `order_manager` (state machine + penjadwalan).

Diagram node & topic ada di [`ARSITEKTUR.md`](ARSITEKTUR.md); diagram state machine dan rumus
penjadwalan di [`CARA_KERJA.md`](CARA_KERJA.md).

## 3. Metodologi & Implementasi

### 3.1 Pemetaan
Dunia restoran (`worlds/restaurant.sdf`) dipetakan dengan SLAM Toolbox sambil robot disetir manual,
menghasilkan `maps/restaurant.pgm` + `.yaml`. Titik berhenti tiap meja diambil dengan node
`pick_points` (tombol *Publish Point* di RViz) dan disimpan di `config/tables.yaml`.

### 3.2 Navigasi
Parameter Nav2 (`config/nav2_params.yaml`) diadaptasi dari parameter TurtleBot3 burger, lalu
di-tuning untuk lorong sempit (≥ 70 cm): `inflation_radius = 0.30`, footprint persegi sesuai badan
Waffle, `cost_scaling_factor = 4.0`. Area dapur & belakang bar ditandai **keepout** agar robot tidak
masuk; **SpeedFilter** menurunkan kecepatan di dekat pintu dapur dan meja (zona ramai).

### 3.3 Manajemen pesanan (`order_manager`)
Node ini berlangganan `/order` (contoh `"3,5,1"`), menyimpan antrean batch, dan menjalankan
state machine `IDLE → LOADING → DELIVERING → SERVING → … → RETURNING → IDLE`. Navigasi nyata
memakai `nav2_simple_commander.BasicNavigator`; mode dummy tersedia untuk tes tanpa Gazebo.
Status terbit di `/robot_status` (JSON). Penanganan keandalan: meja gagal → retry 1× lalu skip;
gagal pulang → retry lalu `GAGAL_PULANG` (menahan batch berikutnya).

### 3.4 Inovasi #1 — Rute optimal
Untuk tiap batch (maksimum 6 meja), dicoba **semua** urutan kunjungan (brute force,
6! = 720 kemungkinan) dan dipilih total jarak `dapur → meja … → dapur` terkecil. Jarak diambil
dari planner Nav2 (`getPath`), fallback Dijkstra pada peta occupancy, fallback jarak lurus.

### 3.5 Inovasi #2 — Penyisipan pesanan dinamis
Saat robot selesai menyajikan satu meja, pesanan baru di antrean digabung ke sisa rute (selama total
meja ≤ kapasitas nampan), lalu urutan dihitung ulang dengan biaya
`jarak + lambda_umur × Σ umur_pesanan`. Meja yang menunggu ≥ `batas_umur` wajib didahulukan
(anti-disalip). Semua fitur dapat dimatikan lewat parameter.

## 4. Pengujian

* **Tes otomatis:** 16 tes `pytest` (parsing, state machine, retry/skip, optimal, sisip) — lulus.
* **Integrasi headless:** `order_manager` + `metrics_logger` + `send_batches` berjalan bersama tanpa
  traceback; satu bug penghitungan metrik ditemukan & diperbaiki (lihat
  [`progress/2026-12-17/INTEGRASI.md`](progress/2026-12-17/INTEGRASI.md)).
* **Build:** `colcon build` sukses dari clone bersih.
* 🔲 **Run Gazebo end-to-end + screenshot:** diambil manual (daftar di [`PROGRESS.md`](PROGRESS.md)).

## 5. Hasil Eksperimen

> **Sumber angka: peta (offline), bukan Gazebo** — dihitung `experiment_offline.py`:
> jarak = jalan terpendek di peta, waktu = jarak/0,12 m/s + muat + saji.

### 5.1 FIFO vs optimal (seed 42, 10 batch)
| Metrik | FIFO | Optimal | Hemat |
| :--- | ---: | ---: | ---: |
| Jarak total | 276,9 m | 248,3 m | **10,4 %** |
| Durasi total | 2451,8 s | 2212,8 s | 9,7 % |

Rata-rata 20 seed lain: hemat **13,2 %** jarak.

### 5.2 Penyisipan dinamis (pesanan tiap 60 s)
| Metrik | Tanpa sisip | Dengan sisip |
| :--- | ---: | ---: |
| Waktu tunggu rata-rata | 842,3 s | 392,3 s |
| Jumlah pulang ke dapur | 10 | 5 |

Grafik: `progress/2026-12-16/eksperimen/offline_seed42_batches.png`, `dinamis_seed42.png`.

## 6. Kesimpulan
RestoBot memenuhi tujuan: satu perintah menyalakan simulasi lengkap, robot menavigasi otonom ke
meja dan kembali, serta menjadwalkan rute secara efisien. Mode optimal menghemat jarak, dan
penyisipan dinamis memangkas waktu tunggu saat ramai. Keterbatasan: angka eksperimen dari peta
(bukan Gazebo penuh); SpeedFilter dan jalur Nav2 perlu validasi run langsung.

## 7. Pembagian Tugas
🔲 *Dilengkapi tim.* Daftar anggota & NRP ada di [`../README.md`](../README.md).

| Nama | NRP | Kontribusi utama |
| :--- | :--- | :--- |
| … | … | … |

## 8. Referensi
1. Nav2 Documentation — https://docs.nav2.org
2. SLAM Toolbox — https://github.com/SteveMacenski/slam_toolbox
3. TurtleBot3 e-Manual — https://emanual.robotis.com/docs/en/platform/turtlebot3/

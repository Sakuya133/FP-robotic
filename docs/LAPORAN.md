<div align="center">

# Laporan Proyek Akhir

## RestoBot — Robot Pelayan Restoran Otonom Berbasis ROS 2

**Mata Kuliah Robotika**

Departemen Teknik Informatika
Fakultas Teknologi Elektro dan Informatika Cerdas
Institut Teknologi Sepuluh Nopember (ITS)

Surabaya — 2026

</div>

---

### Anggota Kelompok

| No | Nama | NRP |
| :-: | :--- | :--- |
| 1 | Maleka Ghaniya | 5025241189 |
| 2 | Jorell Ramos Sinaga | 5025241202 |
| 3 | Denzel Daniels | 5025241228 |
| 4 | Ida Bagus Gde Dimas Sutha Maha | 5025241218 |
| 5 | Mayandra Suhaira Frisiandi | 5025241240 |
| 6 | M. Haziq Ridwan Parsa | 5025251053 |

> 🔲 Kolom kontribusi tiap anggota dilengkapi pada Bab 7.

<div style="page-break-after: always;"></div>

---

## Daftar Isi

1. Pendahuluan
2. Dasar Teori
3. Perancangan Sistem
4. Implementasi
5. Pengujian dan Hasil
6. Pembahasan
7. Pembagian Tugas
8. Kesimpulan dan Saran
9. Daftar Pustaka
10. Lampiran: Panduan Reproduksi (Build & Run)

---

## Abstrak

RestoBot adalah sistem simulasi robot pelayan restoran otonom yang dibangun di atas **ROS 2 Jazzy**
dan **Gazebo Harmonic** menggunakan platform **TurtleBot3**. Sistem menerima pesanan berupa daftar
nomor meja melalui sebuah *topic*, kemudian mengantarkan pesanan dari dapur menuju meja-meja tujuan
dan kembali ke dapur secara otonom dengan memanfaatkan *stack* navigasi **Nav2** (SLAM untuk
pemetaan, AMCL untuk lokalisasi, serta *global planner* dan *local controller* untuk navigasi).

Dua kontribusi utama dikembangkan di atas fungsi dasar tersebut: **(1) penjadwalan rute optimal**,
yaitu pemilihan urutan kunjungan meja dengan total jarak tempuh minimum per *batch* pesanan, dan
**(2) penyisipan pesanan dinamis**, yaitu penggabungan pesanan baru ke dalam rute yang sedang
berjalan dengan mempertimbangkan umur pesanan agar pelanggan lama tidak terus tersalip.

Hasil pengujian pada peta restoran menunjukkan mode optimal menghemat rata-rata **10–13 %** jarak
tempuh dibanding FIFO, dan penyisipan dinamis menurunkan waktu tunggu rata-rata pelanggan hingga
sekitar **50 %** pada kondisi restoran ramai.

**Kata kunci:** ROS 2, Nav2, SLAM, navigasi otonom, penjadwalan rute, robot pelayan.

---

## 1. Pendahuluan

### 1.1 Latar Belakang
Restoran dengan tingkat kunjungan tinggi membutuhkan pelayanan pengantaran makanan yang cepat,
konsisten, dan aman. Robot pelayan otonom berpotensi membantu tugas ini: mengantar makanan ke meja
tanpa menabrak pelanggan maupun perabot, sekaligus mengatur urutan pengantaran agar efisien. Proyek
ini membangun simulasi lengkap robot tersebut sebagai studi penerapan konsep robotika bergerak:
pemetaan, lokalisasi, perencanaan jalur, dan pengendalian gerak.

### 1.2 Rumusan Masalah
1. Bagaimana robot memetakan dan menavigasi ruang restoran secara otonom?
2. Bagaimana menentukan urutan kunjungan meja agar total jarak tempuh minimum?
3. Bagaimana menangani pesanan yang datang ketika robot sedang bertugas?

### 1.3 Tujuan
Membangun simulasi robot pelayan yang dapat dijalankan dengan satu perintah, menerima pesanan
melalui *topic*, menavigasi ke meja dan kembali ke dapur secara otonom, serta menjadwalkan rute
secara efisien.

### 1.4 Batasan Masalah
- Lingkungan berupa simulasi Gazebo (bukan robot fisik).
- Satu robot melayani satu restoran berukuran ± 15 × 14 m dengan 8 meja.
- Kapasitas nampan dibatasi maksimum 6 meja per sekali perjalanan.

---

## 2. Dasar Teori

| Konsep | Peran dalam sistem |
| :--- | :--- |
| **SLAM** (*Simultaneous Localization and Mapping*) | Membangun peta restoran dari data LIDAR sambil robot bergerak. |
| **AMCL** (*Adaptive Monte Carlo Localization*) | Memperkirakan posisi robot pada peta dengan mencocokkan *scan* LIDAR. |
| **Global planner** (NavFn) | Merencanakan jalur terpendek dari posisi robot ke tujuan pada peta global. |
| **Local controller** (DWB) | Mengendalikan roda mengikuti jalur sambil menghindari halangan dinamis. |
| **Costmap & inflation** | Representasi biaya tempuh; dinding "digembungkan" agar robot tidak menempel. |
| **Costmap filter** (Keepout, Speed) | Area terlarang (dapur/bar) dan zona pelan (pintu/meja). |

---

## 3. Perancangan Sistem

### 3.1 Arsitektur
Sistem terdiri atas node pemberi pesanan (`send_batches`), node otak (`order_manager`), node
pencatat metrik (`metrics_logger`), *stack* Nav2, serta simulator Gazebo melalui `ros_gz_bridge`.
Diagram node dan *topic* selengkapnya disajikan pada [`ARSITEKTUR.md`](ARSITEKTUR.md).

### 3.2 Alur Kerja
Robot bekerja mengikuti *state machine*:
`IDLE → LOADING → DELIVERING → SERVING → … → RETURNING → IDLE`.
Rincian tiap state dan rumus penjadwalan disajikan pada [`CARA_KERJA.md`](CARA_KERJA.md).

---

## 4. Implementasi

### 4.1 Pemetaan
Dunia restoran (`worlds/restaurant.sdf`) dipetakan dengan **SLAM Toolbox** (mode `online_async`)
sambil robot dikendalikan manual, menghasilkan `maps/restaurant.pgm` dan `restaurant.yaml`. Titik
berhenti tiap meja diambil melalui node `pick_points` dan disimpan pada `config/tables.yaml`.

### 4.2 Navigasi
Parameter Nav2 (`config/nav2_params.yaml`) diadaptasi dari parameter TurtleBot3 dan di-*tuning* untuk
lorong sempit (≥ 70 cm): `inflation_radius = 0.30`, *footprint* sesuai badan robot, serta
`cost_scaling_factor = 4.0`. Dapur dan area belakang bar ditandai **keepout**; **SpeedFilter**
menurunkan kecepatan pada zona ramai (pintu dapur dan sekitar meja).

### 4.3 Manajemen Pesanan
Node `order_manager` berlangganan `/order`, menyimpan antrean *batch*, dan menjalankan *state
machine* di atas. Navigasi nyata memakai `nav2_simple_commander.BasicNavigator`; tersedia pula mode
*dummy* untuk pengujian tanpa simulator. Status diterbitkan ke `/robot_status` dalam format JSON.
Mekanisme keandalan: meja gagal dicapai → coba ulang 1× lalu dilewati; gagal pulang → coba ulang
lalu masuk state `GAGAL_PULANG` yang menahan *batch* berikutnya.

### 4.4 Inovasi #1 — Rute Optimal
Untuk setiap *batch* (maksimum 6 meja), seluruh kemungkinan urutan kunjungan dicoba secara *brute
force* (6! = 720 kemungkinan) dan dipilih total jarak `dapur → meja … → dapur` terkecil. Jarak
antar titik diambil dari *planner* Nav2 (`getPath`), dengan *fallback* Dijkstra pada peta occupancy,
lalu jarak lurus.

### 4.5 Inovasi #2 — Penyisipan Pesanan Dinamis
Saat robot selesai menyajikan satu meja, pesanan baru pada antrean digabungkan ke sisa rute (selama
total meja ≤ kapasitas nampan), lalu urutan dihitung ulang dengan fungsi biaya:

$$ \text{biaya} = \text{jarak\_total} + \lambda_{umur} \times \sum \text{umur\_pesanan saat tiba} $$

Meja yang menunggu lebih lama dari `batas_umur` wajib didahulukan (anti-tersalip). Seluruh fitur
dapat dinonaktifkan melalui parameter *launch*.

---

## 5. Pengujian dan Hasil

### 5.1 Pengujian Fungsional
| Pengujian | Metode | Hasil |
| :--- | :--- | :--- |
| Unit & logika | 16 kasus `pytest` | Lulus |
| Integrasi antar-node | `order_manager` + `metrics_logger` + `send_batches` | Lulus, tanpa *error* |
| Jalan end-to-end di Gazebo | `bringup.launch.py` + kirim pesanan | Robot melayani rute optimal lalu pulang |
| Ketahanan input | pesanan `--5`, `abc`, kosong, `3,,5` | Node tetap hidup (hanya peringatan) |

Bukti pengujian tersimpan pada [`progress/2026-12-17/`](progress/2026-12-17/).

### 5.2 Hasil Eksperimen

> **Catatan metodologi.** Angka pada tabel berikut dihitung secara *offline* dari peta restoran
> (`experiment_offline.py`): jarak = jalan terpendek pada peta; waktu = jarak ÷ 0,12 m/s ditambah
> waktu muat dan saji. Urutan meja dipilih dengan fungsi yang sama dengan `order_manager`.

**Tabel 5.1 — FIFO vs Optimal (seed 42, 10 batch, 3–5 meja/batch)**

| Metrik | FIFO | Optimal | Penghematan |
| :--- | ---: | ---: | ---: |
| Jarak total | 276,9 m | 248,3 m | **10,4 %** |
| Durasi total | 2451,8 s | 2212,8 s | 9,7 % |

Pada 20 seed lain, mode optimal menghemat rata-rata **13,2 %** jarak tempuh.

**Tabel 5.2 — Penyisipan Dinamis (pesanan tiap 60 s, mode optimal)**

| Metrik | Tanpa Sisip | Dengan Sisip |
| :--- | ---: | ---: |
| Waktu tunggu rata-rata | 842,3 s | 392,3 s |
| Jumlah pulang ke dapur | 10 | 5 |

Grafik: `progress/2026-12-16/eksperimen/offline_seed42_batches.png`, `dinamis_seed42.png`.

---

## 6. Pembahasan
Mode optimal konsisten menurunkan jarak tempuh karena menghilangkan gerakan bolak-balik yang muncul
pada urutan FIFO. Karena ukuran *batch* kecil (≤ 6 meja), pendekatan *brute force* sudah memberikan
solusi optimal dalam waktu milidetik tanpa perlu heuristik. Penyisipan dinamis paling bermanfaat
saat restoran ramai; pada kondisi sepi hasilnya setara dengan tanpa sisip sehingga tidak merugikan.
Keterbatasan utama: angka eksperimen berasal dari perhitungan peta, sedangkan validasi penuh di
Gazebo (termasuk efek SpeedFilter dan KeepoutFilter) memerlukan pengujian lanjutan secara visual.

---

## 7. Pembagian Tugas
🔲 *Dilengkapi oleh tim.*

| Nama | Kontribusi Utama |
| :--- | :--- |
| … | … |

---

## 8. Kesimpulan dan Saran
**Kesimpulan.** Sistem RestoBot berhasil memenuhi seluruh tujuan: dijalankan dengan satu perintah,
menerima pesanan melalui *topic*, menavigasi otonom ke meja dan kembali ke dapur, serta menjadwalkan
rute secara efisien. Mode optimal menghemat jarak tempuh dan penyisipan dinamis memangkas waktu
tunggu saat ramai.

**Saran.** Pengembangan lanjutan dapat mencakup validasi menyeluruh di Gazebo dengan pengukuran
`/odom` nyata, dukungan lebih dari satu robot, serta model kapasitas nampan yang lebih realistis.

---

## 9. Daftar Pustaka
1. Open Navigation. *Nav2 Documentation*. https://docs.nav2.org
2. S. Macenski et al. *SLAM Toolbox*. https://github.com/SteveMacenski/slam_toolbox
3. ROBOTIS. *TurtleBot3 e-Manual*. https://emanual.robotis.com/docs/en/platform/turtlebot3/

---

## 10. Lampiran — Panduan Reproduksi (Build & Run)

Agar hasil pada laporan ini dapat direproduksi, berikut langkah lengkap dari nol.

### 10.1 Prasyarat
Ubuntu 24.04, ROS 2 Jazzy, dan Gazebo Harmonic sudah terpasang. Lalu pasang dependensi:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-ros-gz ros-jazzy-turtlebot3-gazebo ros-jazzy-turtlebot3-teleop ros-jazzy-rviz2 \
  python3-colcon-common-extensions python3-yaml python3-pil python3-matplotlib python3-pytest
```

### 10.2 Build
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Sakuya133/FP-robotic.git FP-robotic
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source ~/ros2_ws/install/setup.bash          # ulangi di SETIAP terminal baru
```

### 10.3 Uji otomatis (tanpa Gazebo)
```bash
cd ~/ros2_ws/src/FP-robotic/resto_bot
python3 -m pytest -v test/                    # 16 tes
```

### 10.4 Jalankan simulasi penuh (satu perintah)
```bash
# Terminal 1 — Gazebo + Nav2 + RViz + order_manager
ros2 launch resto_bot bringup.launch.py mode:=optimal
# tunggu log: "order_manager siap | mode=optimal use_nav2=True | 8 meja termuat"
```
```bash
# Terminal 2 — kirim pesanan & pantau
ros2 topic pub --once /order std_msgs/msg/String "{data: '4,1,6,3'}"
ros2 topic echo /robot_status
# demo penyisipan dinamis yang andal (jangan pakai --once):
ros2 run resto_bot send_batches --ros-args -p seed:=42 -p n_batches:=10
```

### 10.5 Reproduksi angka eksperimen (offline, tanpa Gazebo)
```bash
cd ~/ros2_ws/src/FP-robotic
python3 experiment_offline.py --out hasil_offline
python3 analyze_experiment.py \
  --fifo hasil_offline/offline_fifo_seed42 \
  --optimal hasil_offline/offline_optimal_seed42 \
  --out hasil_offline --name offline_seed42
```

### 10.6 Mematikan fitur bila bermasalah saat demo
```bash
ros2 launch resto_bot bringup.launch.py mode:=fifo dynamic_insert:=false jarak_nav2:=false
```

> Panduan demo per terminal yang lebih lengkap: [`DEMO.md`](DEMO.md).

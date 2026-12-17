# RestoBot — Autonomous Waiter Robot

Proyek Akhir (Final Project) Mata Kuliah Robotika — Teknik Informatika, Institut Teknologi Sepuluh Nopember (ITS).

## Deskripsi

**RestoBot** adalah robot pelayan restoran otonom berbasis **ROS 2 Jazzy** yang disimulasikan di
**Gazebo Harmonic** dengan robot **TurtleBot3 Waffle** (`resto_waffle`). Alurnya:

1. **Pemetaan (SLAM)** — peta restoran (`maps/restaurant.pgm` + `.yaml`) dibuat dengan **SLAM Toolbox**.
2. **Navigasi otonom (Nav2)** — robot berangkat dari depan dapur ke titik berhenti di samping meja
   (`config/tables.yaml`), menghindari halangan, lalu kembali ke dapur. Dapur dan area belakang bar
   ditandai **keepout** supaya robot tidak masuk.
3. **Manajemen pesanan** — `order_manager` menerima pesanan di topic `/order` (mis. `"3,5,1"`),
   menyimpan antrean, dan menjalankan state machine
   `IDLE → LOADING → DELIVERING → SERVING → … → RETURNING → IDLE`.
4. **Inovasi** — mode **optimal** (urutan meja dengan jarak terpendek) dan **sisip pesanan dinamis**
   (pesanan baru digabung ke rute yang sedang berjalan, dengan prioritas umur pesanan).
5. **Eksperimen** — `send_batches` + `metrics_logger` + `analyze_experiment.py` untuk membandingkan
   FIFO vs optimal, plus `experiment_offline.py` untuk eksperimen tanpa Gazebo.

---

## Anggota Kelompok & Peran

| Nama | NRP | Peran |
| :--- | :--- | :--- |
| Maleka Ghaniya | 5025241189 | Denah ukuran (`denah_ukuran.png`), world Gazebo `restaurant.sdf`, robot `resto_waffle`, `restaurant_world.launch.py`, halangan demo (`obstacle_box`, `obstacle_zigzag`), & laporan README |
| Jorell Ramos Sinaga | 5025241202 | Integrasi `bringup.launch.py`, `send_batches.py`, `metrics_logger.py`, `analyze_experiment.py`, & perbaikan executor `BasicNavigator` |
| Denzel Daniels | 5025241228 | Dekorasi visual world Gazebo `restaurant.sdf`, penulisan awal `README.md`, & dukungan materi demo/slide |
| Ida Bagus Gde Dimas Sutha Maha | 5025241218 | `order_manager.py`, `rute.py` (mode optimal, sisip dinamis, pytest), `SpeedFilter`, `experiment_offline.py`, `pick_points.py`, & dokumentasi teknis |
| Mayandra Suhaira Frisiandi | 5025241240 | Konfigurasi & tuning Nav2 lorong sempit (`nav2_params.yaml`) serta `KeepoutFilter` dapur & bar (`create_keepout.py`, `keepout_mask`) |
| M. Haziq Ridwan Parsa | 5025251053 | Pemetaan SLAM Toolbox (`mapping.launch.py`, `maps/restaurant.*`) & pencatatan koordinat meja (`config/tables.yaml`) |

---

## Versi & Dependensi

* **OS**: Ubuntu **24.04 LTS** (native, WSL2, atau VM)
* **ROS 2**: **Jazzy Jalisco** (konfigurasi Nav2 & bridge dibuat untuk Jazzy; Humble tidak didukung)
* **Simulator**: Gazebo **Harmonic** via `ros_gz`
* **Navigasi**: Nav2 (`navigation2`, `nav2_bringup`, `nav2_simple_commander`) & SLAM Toolbox
* **Python**: `python3-yaml`, `python3-pil` (Pillow, baca peta), `python3-matplotlib` (grafik),
  `python3-pytest` (tes)
* **Pesan ROS**: `std_msgs`, `geometry_msgs`, `nav_msgs`

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-ros-gz \
  ros-jazzy-turtlebot3-gazebo \
  ros-jazzy-turtlebot3-teleop \
  ros-jazzy-rviz2 \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-yaml python3-pil python3-matplotlib python3-pytest
```

---

## Build

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/Sakuya133/FP-robotic.git FP-robotic

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source ~/ros2_ws/install/setup.bash
```

Tambahkan `source ~/ros2_ws/install/setup.bash` di **setiap terminal baru**.

Tes otomatis (tanpa Gazebo):

```bash
cd ~/ros2_ws/src/FP-robotic/resto_bot
python3 -m pytest -v test/
```

---

## Alur Program (End-to-End)

Dengan satu perintah `ros2 launch resto_bot bringup.launch.py mode:=optimal`, inilah yang terjadi
dari awal sampai robot melayani pesanan (urutan nyata dari hasil run):

1. **Set environment** — `TURTLEBOT3_MODEL=waffle` di-set dari dalam launch (user tak perlu export).
2. **Gazebo + world** — `restaurant.sdf` dimuat, robot `resto_waffle` di-spawn di depan dapur,
   `ros_gz_bridge` menyambung `/scan`, `/odom`, `/cmd_vel`, `/clock`, `/tf`.
3. **Nav2 aktif** — `map_server` (peta restoran) + `amcl` + `planner_server` + `controller_server`
   + `bt_navigator`, ditambah **keepout filter** (dapur & bar) dan **speed filter** (zona pelan
   pintu dapur & meja). Lifecycle `autostart` → semua node langsung aktif.
4. **RViz** — menampilkan peta, robot, laser, costmap, dan jalur (bisa dimatikan `rviz:=false`).
5. **order_manager siap** — setelah ±10 detik node ini jalan, memanggil `setInitialPose(dapur)` +
   `waitUntilNav2Active()`, jadi robot **langsung terlokalisasi di dapur tanpa klik 2D Pose Estimate**:
   ```
   [order_manager]: Nav2 aktif, siap menerima goal
   [order_manager]: order_manager siap | mode=optimal use_nav2=True dynamic_insert=True | 8 meja termuat
   ```
6. **Kirim pesanan** → `order_manager` merencanakan rute (FIFO vs optimal), lalu menjalankan
   state machine `IDLE → LOADING → DELIVERING → SERVING → … → RETURNING → IDLE`:
   ```
   [order_manager]: pesanan diterima -> batch [4, 1, 6, 3]
   [order_manager]: [PLAN] fifo [4, 1, 6, 3] = 22.06 m | optimal [4, 6, 3, 1] = 18.68 m | hemat 3.37 m
   [order_manager]: IDLE -> LOADING
   [order_manager]: LOADING -> DELIVERING(4)
   ```
   Nav2 (`getPath`) dipakai menghitung jarak tiap urutan; mode optimal memilih rute terpendek.
7. **Sisip dinamis** — kalau pesanan baru datang saat robot masih jalan, mejanya digabung ke sisa
   rute (≤ kapasitas nampan) dan urutan dihitung ulang; `/robot_status` menampilkan
   `route`, `inserted`, dan `umur_tertua`.
8. **Pulang** — setelah semua meja terlayani, robot kembali ke dapur (`RETURNING → IDLE`) dan siap
   menerima batch berikutnya. Gagal pulang → retry lalu `GAGAL_PULANG` (batch berikutnya ditahan).

> Diagram node & topic: [`docs/ARSITEKTUR.md`](docs/ARSITEKTUR.md). Diagram state machine & rumus
> penjadwalan: [`docs/CARA_KERJA.md`](docs/CARA_KERJA.md). Panduan demo per terminal: [`docs/DEMO.md`](docs/DEMO.md).

---

## Cara Menjalankan

### 1. Mapping (opsional — peta sudah ada di `maps/`)

```bash
# Terminal 1: Gazebo + SLAM Toolbox + RViz
ros2 launch resto_bot mapping.launch.py
# Terminal 2: setir robot dengan keyboard
TURTLEBOT3_MODEL=waffle ros2 run turtlebot3_teleop teleop_keyboard
# Terminal 3: simpan peta (selagi mapping masih jalan)
ros2 run nav2_map_server map_saver_cli -f restaurant --ros-args -p use_sim_time:=true
```

Kalau peta dibuat ulang, koordinat di `config/tables.yaml` harus dicek lagi
(ambil titik baru dengan `ros2 run resto_bot pick_points` + tombol *Publish Point* di RViz).

### 2. Bringup (Gazebo + Nav2 + keepout + RViz + order_manager)

```bash
ros2 launch resto_bot bringup.launch.py                 # mode fifo
ros2 launch resto_bot bringup.launch.py mode:=optimal   # mode optimal
ros2 launch resto_bot bringup.launch.py --show-args     # lihat semua argumen
```

Argumen penting:

| Argumen | Default | Arti |
| :--- | :--- | :--- |
| `mode` | `fifo` | `fifo` atau `optimal`. Nilai lain → log error dan pakai `fifo` |
| `dynamic_insert` | `true` | sisip pesanan baru ke rute yang sedang berjalan |
| `jarak_nav2` | `true` | mode optimal pakai panjang jalur planner Nav2; `false` = jarak BFS dari peta |
| `lambda_umur` | `0.5` | bobot umur pesanan saat sisip (`0` = hanya jarak) |
| `set_initial_pose` | `true` | `false` kalau order_manager di-restart saat robot tidak di dapur |
| `headless` / `rviz` | `false` / `true` | Gazebo tanpa GUI / nyalakan RViz |
| `order_delay` | `10.0` | jeda (detik) sebelum order_manager dinyalakan |

### 3. Kirim pesanan

```bash
# satu pesanan: meja 3, 5, dan 1
ros2 topic pub --once /order std_msgs/msg/String "{data: '3,5,1'}"
# lihat status robot (state, rute, meja yang disisipkan, umur pesanan)
ros2 topic echo /robot_status
# kirim 10 batch acak (seed 42) satu per satu
ros2 run resto_bot send_batches
```

Pesanan yang salah format (`"--5"`, `"abc"`, `""`, `"3,,5"`) hanya memunculkan peringatan, node
tetap hidup. Meja dobel dalam satu pesanan (`"3,3"`) dilayani sekali.

### 4. Munculkan halangan di lorong

#### Mode zigzag — 7 kotak slalom di lorong utama (rekomendasi demo)

```bash
ros2 run ros_gz_sim create -name obstacle_zigzag -file "$(ros2 pkg prefix resto_bot)/share/resto_bot/models/obstacle_zigzag/model.sdf" -x -1.12 -y 0.70 -z 0.0
```

Hapus:

```bash
gz service -s /world/default/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "obstacle_zigzag" type: MODEL'
```

#### Mode 1 kotak — robot mencari jalan memutar

```bash
ros2 run ros_gz_sim create -name obstacle_1 -file "$(ros2 pkg prefix resto_bot)/share/resto_bot/models/obstacle_box/model.sdf" -x -1.10 -y -0.80 -z 0.0
```

| Lokasi Lorong | `-x` | `-y` | Efek saat Demo |
| :--- | :---: | :---: | :--- |
| Lorong utama dining (default, antara meja & bar) | `-1.10` | `-0.80` | Robot menghindari kotak di koridor utama |
| Lorong dekat Meja 3 & Meja 5 | `-4.30` | `-1.50` | Jalur ke Meja 3 dan 5 memutar (+1,7 m dan +2,1 m di peta) |
| Lorong antara Meja 1 & Meja 3 | `-4.20` | `0.80` | Jalur ke Meja 1 memutar (+2,7 m di peta) |

Hapus:

```bash
gz service -s /world/default/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "obstacle_1" type: MODEL'
```

Semua posisi di atas sudah dicek dengan `python3 cek_halangan.py`: tepi kotak berjarak >= 0,5 m dari
titik berhenti dapur dan semua meja, dan semua meja tetap bisa dicapai. Posisi lama
`(-3.35, -1.22)` ternyata **tepat di titik berhenti Meja 6** (Meja 6 jadi tak terjangkau), dan
`(-4.58, 0.00)` hanya 0,35 m dari titik berhenti Meja 3, jadi keduanya diganti.

> Catatan: lidar TurtleBot3 hanya melihat kaki kursi, jadi di peta lorong antar meja terlihat
> lebih lebar dari aslinya. Tambahan jarak di tabel dihitung dengan robot menjaga jarak 0,25 m
> dari halangan; kalau Nav2 memilih menyelinap di celah sempit, robot tetap harus menghindari
> kotak. Untuk demo jalan memutar yang paling jelas, pakai **mode zigzag**.

### 5. Eksperimen

**Di Gazebo (FIFO vs optimal):**

```bash
# Terminal 1
ros2 launch resto_bot bringup.launch.py mode:=fifo dynamic_insert:=false
# Terminal 2
ros2 run resto_bot metrics_logger --ros-args -p use_sim_time:=true -p run_name:=fifo_seed42
# Terminal 3
ros2 run resto_bot send_batches --ros-args -p seed:=42 -p n_batches:=10
# ulangi dengan mode:=optimal dynamic_insert:=false dan run_name:=optimal_seed42, lalu:
python3 analyze_experiment.py --fifo ~/resto_metrics/fifo_seed42 --optimal ~/resto_metrics/optimal_seed42
```

**Offline, tanpa Gazebo (dari peta):**

```bash
python3 experiment_offline.py --out hasil_offline
python3 analyze_experiment.py --fifo hasil_offline/offline_fifo_seed42 \
    --optimal hasil_offline/offline_optimal_seed42 --out hasil_offline --name offline_seed42
```

---

## Mode Pelayanan

### FIFO

Meja dikunjungi persis sesuai urutan di pesanan.

### Optimal (inovasi #1)

Untuk satu batch, robot mencoba **semua urutan meja** lalu memilih urutan dengan total jarak
`dapur → meja … → dapur` paling kecil.

* **Kenapa brute force?** Satu batch paling banyak 6 meja, jadi hanya ada 6! = **720** urutan.
  Komputer menghitungnya dalam hitungan milidetik dan hasilnya **pasti** optimal.
* **Jarak antar titik** (disimpan di cache):
  1. `use_nav2:=true` → panjang jalur dari planner Nav2 (`BasicNavigator.getPath()`),
  2. kalau gagal / mode dummy → jarak jalan di peta occupancy (BFS/Dijkstra, robot dijaga 0,20 m
     dari dinding, area keepout tidak dilewati),
  3. terakhir → jarak garis lurus.
* Setiap batch dicatat di log: `[PLAN] fifo [2, 1, 6, 3, 8] = 33.03 m | optimal [2, 8, 1, 3, 6] = 27.43 m`.

### Sisip pesanan dinamis + prioritas umur (inovasi #2)

Setiap kali robot selesai menyajikan di satu meja, `order_manager` mengecek antrean. Kalau ada
pesanan baru, mejanya **digabung ke sisa rute** (selama total meja dalam satu perjalanan ≤
`max_meja` = 6, kapasitas nampan), lalu urutan sisa rute dihitung ulang dengan biaya:

```
biaya = total_jarak + lambda_umur × Σ umur_pesanan tiap meja saat robot tiba
umur_pesanan saat tiba = umur sekarang + (jarak sampai meja itu / kecepatan_robot) + waktu menyajikan meja sebelumnya
```

* `lambda_umur = 0.5` berarti 1 detik menunggu dihargai sama dengan 0,5 m jalan tambahan.
* **Anti disalip:** meja yang pesanannya sudah menunggu ≥ `batas_umur` (120 s) **wajib** dikunjungi
  lebih dulu, jadi pesanan lama tidak terus-terusan disalip pesanan baru.
* Meja yang sudah ada di sisa rute tidak dikunjungi dua kali (waktu pesan yang lebih lama dipakai).
* Mode `fifo` + sisip: meja baru ditaruh di belakang sisa rute.
* `/robot_status` berisi `route`, `inserted` (meja yang disisipkan), `umur_tertua`, `umur_meja`.
* **Asumsi model:** makanan untuk meja sisipan dianggap sudah ikut terbawa di nampan robot. Di
  restoran sungguhan, sisip hanya masuk akal untuk barang yang sudah ada di robot.

### Keandalan

* Meja gagal dicapai → **coba lagi 1×**, baru dilewati.
* Gagal pulang ke dapur → coba lagi 1×; kalau tetap gagal, state `GAGAL_PULANG`: batch berikutnya
  **ditahan** dan robot mencoba pulang lagi tiap 10 detik.
* Semua fitur baru bisa dimatikan: `mode:=fifo dynamic_insert:=false jarak_nav2:=false`.

---

## Hasil Eksperimen

> **Sumber angka: PETA, bukan Gazebo.** Pada saat penulisan, Nav2/Gazebo belum bisa dijalankan di
> mesin pengujian, jadi angka di bawah dihitung `experiment_offline.py` dari peta restoran:
> jarak = jalan terpendek di peta, waktu = jarak / 0,12 m/s + 3 s muat + 3 s saji per meja.
> Urutan meja dipilih dengan fungsi yang sama dengan `order_manager`. Data & log lengkap di
> `docs/progress/2026-12-16/`.

### FIFO vs optimal (seed 42, 10 batch, 3–5 meja per batch)

| Metrik | FIFO | Optimal | Hemat |
| :--- | ---: | ---: | ---: |
| Jarak total | 276,9 m | 248,3 m | **10,4 %** |
| Durasi total | 2451,8 s | 2212,8 s | 9,7 % |
| Waktu tunggu rata-rata per meja | 113,4 s | 111,3 s | 1,9 % |

Di 20 seed lain (1–20), mode optimal menghemat rata-rata **13,2 %** jarak (min 5,3 %, maks 17,6 %).

![Jarak & durasi per batch](docs/progress/2026-12-16/eksperimen/offline_seed42_batches.png)

### Sisip pesanan dinamis (pesanan datang tiap 60 detik, mode optimal)

| Metrik | `dynamic_insert=false` | `dynamic_insert=true` |
| :--- | ---: | ---: |
| Jarak total | 248,3 m | 153,2 m |
| Waktu tunggu rata-rata per meja | 842,3 s | 392,3 s |
| Waktu tunggu terlama | 1598,0 s | 755,0 s |
| Semua pesanan selesai | 2212,8 s | 1369,8 s |
| Jumlah pulang ke dapur | 10 | 5 |

Sisip pesanan paling berguna saat restoran ramai (pesanan datang lebih cepat dari robot
menyelesaikannya). Saat sepi (pesanan tiap 240 s) hasilnya sama dengan tanpa sisip.

![Sisip pesanan dinamis](docs/progress/2026-12-16/eksperimen/dinamis_seed42.png)

---

## Dokumentasi Simulasi

### 1. Peta Restoran, Keepout Zone, & Navigasi Otonom (RViz2)
Tampilan RViz2 menunjukkan peta restoran hasil SLAM, zona **keepout** pada area dapur dan belakang bar (warna ungu/pink), lokalisasi AMCL (partikel hijau), *scan* LIDAR (merah), *costmap inflation*, serta jalur global Nav2 menuju meja pelanggan (status Nav2 `active`).

![RViz2 Peta Restoran, Keepout, dan Jalur Nav2](docs/screenshot/rviz_peta_keepout_nav2.jpg)

### 2. Pengiriman Pesanan `/order` & Perencanaan Rute Real-Time
Pengiriman pesanan *batch* (`4,1,6,3`) melalui topic `/order` dari terminal WSL yang langsung diproses `order_manager` dan divisualisasikan sebagai jalur navigasi di RViz2.

![Kirim Pesanan /order dan Perencanaan Rute di RViz2](docs/screenshot/order_dan_rviz_plan.jpg)

Tampilan Gazebo pada sesi yang sama: robot pelayan `resto_waffle` (ber-rak nampan) berhasil menavigasi otonom dari depan dapur dan berhenti tepat di samping meja pelanggan untuk menyajikan pesanan.

![Robot RestoBot Melayani Meja di Gazebo Harmonic](docs/screenshot/gazebo_serving_table.jpg)

### 3. Demo Halangan Zigzag di Lorong Utama (Gazebo Harmonic)
Tujuh kotak halangan oranye (`obstacle_zigzag`) yang di-spawn secara *on-the-fly* di lorong utama restoran untuk menguji *obstacle avoidance* dan *replanning* Nav2.

![Gazebo Harmonic dengan 7 Kotak Halangan Zigzag](docs/screenshot/gazebo_obstacle_zigzag.jpg)

### 4. Grafik Node & Topic (`rqt_graph`)

#### a. Alur Inti Sistem (`ros_gz_bridge`, `order_manager`, `metrics_logger`)
Tampilan ringkas (filter `Debug` aktif, tanpa stack Nav2) yang memperlihatkan koneksi inti: `/cmd_vel` ↔ `/ros_gz_bridge` → `/odom`, `/imu`, `/scan`, `/joint_states` → `/robot_state_publisher` → `/tf`, serta alur pesanan `/order` → `/order_manager` → `/robot_status` → `/metrics_logger` (terhubung ke `/odom`).

![rqt_graph Alur Inti RestoBot](docs/screenshot/rqt_graph_core.jpg)

#### b. Grafik Sistem Penuh saat `bringup.launch.py` (Nav2 + Keepout + Speed Filter + RViz2)
Tampilan lengkap saat seluruh stack `bringup.launch.py` aktif, memperlihatkan *action* Nav2 (`/navigate_to_pose`, `/navigate_through_poses`, `/follow_waypoints`), `/initialpose`, `/rviz2`, server filter (`/keepout_mask_server`, `/speed_mask_server`, `*_costmap_filter_info_server`, `/lifecycle_manager_keepout`), beserta topic sistem (`/clock`, `/bond`, `/rosout`).

![rqt_graph Sistem Penuh Bringup Nav2](docs/screenshot/rqt_graph_full_nav2.jpg)
## Laporan Proyek Akhir

> Versi cetak terpisah juga tersedia di [`docs/LAPORAN.md`](docs/LAPORAN.md).

### Abstrak

**RestoBot** adalah sistem simulasi robot pelayan restoran otonom berbasis **ROS 2 Jazzy** dan **Gazebo Harmonic** menggunakan platform **TurtleBot3 Waffle** (`resto_waffle`). Sistem menerima pesanan berupa daftar nomor meja melalui topic `/order`, lalu menavigasikan robot dari depan dapur menuju meja pelanggan dan kembali ke dapur secara otonom menggunakan *stack* **Nav2** (SLAM Toolbox, AMCL, NavFn, DWB, *KeepoutFilter*, *SpeedFilter*, dan *Collision Monitor*). Dua inovasi utama dikembangkan di atas fungsi dasar tersebut: **(1) penjadwalan rute optimal** untuk meminimalkan total jarak tempuh per *batch*, dan **(2) penyisipan pesanan dinamis dengan prioritas umur** agar pesanan baru digabung ke rute berjalan tanpa menelantarkan pelanggan lama. Pengujian pada peta restoran (`15 × 14 m`, 8 meja) menunjukkan mode optimal menghemat **10,4 %** jarak pada seed 42 (rata-rata **13,2 %** di 20 seed lain), dan penyisipan dinamis memangkas waktu tunggu rata-rata pelanggan hingga **53,4 %** (`842,3 s → 392,3 s`) pada kondisi restoran ramai.

### 1. Pendahuluan

- **Latar Belakang:** Restoran dengan tingkat kunjungan tinggi membutuhkan pengantaran makanan yang cepat, konsisten, dan aman. Proyek ini membangun simulasi lengkap robot pelayan restoran sebagai studi penerapan konsep *mobile robotics*: pemetaan (SLAM), lokalisasi (AMCL), perencanaan jalur, pengendalian gerak, penghindaran halangan, dan optimasi penjadwalan pesanan.
- **Rumusan Masalah:**
  1. Bagaimana robot memetakan dan menavigasi ruang restoran (lorong ≥ 70 cm) secara otonom dan aman?
  2. Bagaimana menentukan urutan kunjungan meja agar total jarak tempuh minimum?
  3. Bagaimana menangani pesanan baru yang masuk saat robot sedang bertugas tanpa membuat pesanan lama terus tersalip?
- **Tujuan:** Membangun simulasi robot pelayan yang dapat dijalankan dengan satu perintah (`bringup.launch.py`), menerima pesanan melalui `/order`, bernavigasi otonom ke meja dan kembali ke dapur, serta menjadwalkan rute secara efisien.
- **Batasan Masalah:** Lingkungan berupa simulasi Gazebo Harmonic (bukan robot fisik); 1 robot (`resto_waffle`) melayani restoran `15 × 14 m` berisi 8 meja; kapasitas nampan maksimum 6 meja per perjalanan (`max_meja = 6`).

### 2. Dasar Teori

| Konsep | Peran dalam Sistem |
| :--- | :--- |
| **SLAM** (*Simultaneous Localization and Mapping*) | Membangun peta restoran (`maps/restaurant.*`) dari data LIDAR 2D saat robot bergerak (SLAM Toolbox `online_async`). |
| **AMCL** (*Adaptive Monte Carlo Localization*) | Memperkirakan posisi robot (`map → odom`) pada peta dengan mencocokkan *scan* LIDAR. |
| **Global Planner (NavFn)** | Merencanakan jalur terpendek bebas tabrakan pada peta global. |
| **Local Controller (DWB)** | Mengendalikan roda (`/cmd_vel`) mengikuti jalur global sambil menghindari halangan dinamis. |
| **Costmap & Inflation** | Representasi biaya ruang; dinding dan meja digembungkan (`inflation_radius = 0,30 m`) agar robot menjaga jarak aman. |
| **Costmap Filters (Keepout & Speed)** | *KeepoutFilter* melarang masuk area dapur & belakang bar; *SpeedFilter* menurunkan kecepatan di pintu dapur & sekitar meja. |
| **Collision Monitor** | Pengaman independen dengan zona `polygon_stop` dan `polygon_slowdown` sesuai ukuran badan TurtleBot3 Waffle. |

### 3. Perancangan Sistem & Arsitektur

#### Denah Restoran (`15,0 m × 14,0 m`, seluruh lorong ≥ 70 cm)

![Denah Restoran dan Ukuran](docs/denah_ukuran.png)

#### Diagram Node & Topic (ROS 2)

```mermaid
flowchart LR
    subgraph INPUT["Pemberi pesanan"]
        SB["send_batches\n(node)"]
        CLI["ros2 topic pub /order\n(manual)"]
    end

    subgraph OTAK["Otak"]
        OM["order_manager\n(node)"]
        ML["metrics_logger\n(node)"]
    end

    subgraph NAV2["Nav2 stack"]
        BT["bt_navigator"]
        PL["planner_server"]
        CT["controller_server"]
        CM["costmap global & lokal\n(+ keepout + speed filter)"]
        AM["amcl\n(lokalisasi)"]
        MS["map_server\n(peta restoran)"]
        FS["keepout & speed\nmask + filter_info server"]
    end

    subgraph SIM["Simulasi"]
        GZ["Gazebo Harmonic\n(restaurant.sdf)"]
        BR["ros_gz_bridge"]
        RV["RViz2\n(tampilan saja)"]
    end

    CLI -->|/order String| OM
    SB -->|/order String| OM
    OM -->|/robot_status String| ML
    OM -->|/robot_status String| SB

    OM <-->|"NavigateToPose action\n+ getPath (jalur)"| BT
    BT --> PL
    BT --> CT
    PL --- CM
    CT --- CM
    MS -->|/map| AM
    MS -->|/map| CM
    FS -->|filter_info + mask| CM
    AM -->|TF map->odom| CT

    CT -->|/cmd_vel TwistStamped| BR
    BR -->|cmd_vel| GZ
    GZ -->|/scan /odom /clock /tf| BR
    BR -->|/scan| CM
    BR -->|/odom| ML
    BR -->|/clock| OM

    CM -.tampil.-> RV
    AM -.tampil.-> RV
```

#### Diagram State Machine `order_manager`

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> LOADING: ada batch di antrean
    LOADING --> DELIVERING: makanan selesai dimuat (load_time)
    DELIVERING --> SERVING: tiba di meja
    SERVING --> DELIVERING: masih ada meja berikutnya
    SERVING --> RETURNING: semua meja selesai
    RETURNING --> IDLE: tiba di dapur
    RETURNING --> GAGAL_PULANG: gagal pulang (setelah retry 1x)
    GAGAL_PULANG --> IDLE: berhasil pulang di percobaan berikutnya
```

### 4. Implementasi & Pengujian Fungsional

| Pengujian | Metode | Hasil |
| :--- | :--- | :--- |
| Unit & logika (`rute.py`, `order_manager.py`) | 16 kasus uji `pytest` (`resto_bot/test/`) | **Lulus (16/16)** |
| Integrasi 3 node | `order_manager` + `metrics_logger` + `send_batches` | **Lulus**, tanpa *error*, `Ctrl+C` bersih |
| Ketahanan input `/order` | `"--5"`, `"abc"`, kosong, `"3,,5"`, `"3,3"` | **Lulus** — hanya *warning*, node tetap hidup |
| Validasi posisi kotak demo | `python3 cek_halangan.py` | **Lulus** — jarak ≥ 0,5 m dari semua meja |
| Navigasi end-to-end di Gazebo | `bringup.launch.py mode:=optimal` + kirim pesanan | Robot melayani rute optimal lalu kembali ke dapur |

Bukti log lengkap tersedia di [`docs/progress/2026-12-16/`](docs/progress/2026-12-16/) dan [`docs/progress/2026-12-17/`](docs/progress/2026-12-17/).

### 5. Pembahasan

Mode optimal secara konsisten mengurangi jarak tempuh karena menghilangkan gerak bolak-balik pada urutan FIFO; karena ukuran *batch* dibatasi ≤ 6 meja (`6! = 720`), *brute force* menghasilkan solusi optimal eksak dalam milidetik. Penyisipan dinamis paling efektif saat restoran ramai (menurunkan waktu tunggu rata-rata `842,3 s → 392,3 s` dan pulang ke dapur `10 → 5`), sementara saat sepi hasilnya setara tanpa sisip sehingga tidak merugikan. Keterbatasan utama: angka eksperimen 10 *batch* berasal dari evaluasi peta (*offline*), sedangkan validasi pengukuran `/odom` penuh di Gazebo (termasuk efek *SpeedFilter* dan *KeepoutFilter*) menjadi bahan pengujian lanjutan secara visual saat demo.

### 6. Kesimpulan & Saran

- **Kesimpulan:** Sistem RestoBot berhasil memenuhi seluruh tujuan: dijalankan dengan satu perintah, menerima pesanan lewat `/order`, menavigasi otonom ke meja dan kembali ke dapur dengan pengamanan *keepout*, *speed zone*, dan *collision monitor*, serta meningkatkan efisiensi lewat mode optimal (hemat 10,4–13,2 % jarak) dan sisip dinamis (hemat >50 % waktu tunggu saat ramai).
- **Saran:** Validasi penuh 10 *batch* langsung di Gazebo menggunakan `/odom` nyata, dukungan multi-robot dengan koordinasi lorong, serta pemodelan kapasitas nampan yang membedakan pesanan baru dari dapur vs item siap saji.

### 7. Daftar Pustaka

1. Open Navigation LLC. *Nav2 Documentation*. https://docs.nav2.org
2. S. Macenski & I. Jambrecic. *SLAM Toolbox: SLAM for the Dynamic World*. https://github.com/SteveMacenski/slam_toolbox
3. ROBOTIS Co., Ltd. *TurtleBot3 e-Manual*. https://emanual.robotis.com/docs/en/platform/turtlebot3/
4. Open Robotics. *Gazebo Harmonic & ros_gz Documentation*. https://gazebosim.org/docs/harmonic/

---

## Struktur Folder

```
└── FP-robotic/
    ├── docs/
    │   ├── progress/
    │   │   ├── 2026-12-16/
    │   │   └── 2026-12-17/
    │   ├── screenshot/
    │   │   ├── gazebo_obstacle_zigzag.jpg
    │   │   ├── gazebo_serving_table.jpg
    │   │   ├── order_dan_rviz_plan.jpg
    │   │   ├── rqt_graph_core.jpg
    │   │   ├── rqt_graph_full_nav2.jpg
    │   │   └── rviz_peta_keepout_nav2.jpg
    │   ├── denah_ukuran.png
    │   ├── ARSITEKTUR.md
    │   ├── CARA_KERJA.md
    │   ├── DEMO.md
    │   ├── LAPORAN.md
    │   └── PROGRESS.md
    ├── resto_bot/
    │   ├── config/
    │   │   ├── mapper_params_restaurant.yml
    │   │   ├── nav2_params.yaml
    │   │   ├── tables.yaml
    │   │   ├── tables_dummy.yaml
    │   │   └── resto_waffle_bridge.yaml
    │   ├── launch/
    │   │   ├── bringup.launch.py
    │   │   ├── mapping.launch.oy
    │   │   └── restaurant_world.launch.py
    │   ├── maps/
    │   │   ├── restaurant.pgm
    │   │   ├── restaurant.yaml
    │   │   ├── tb3_world.pgm
    │   │   ├── tb3_world.yaml
    │   │   ├── keepout_mask.pgm
    │   │   ├── keepout_mask.yaml
    │   │   ├── speed_mask.pgm
    │   │   └── speed_mask.yaml
    │   ├── models/
    │   │   ├── obstacle_box/
    │   │   │   ├── model.config
    │   │   │   └── model.sdf
    │   │   ├── obstacle_zigzag/
    │   │   │   ├── model.config
    │   │   │   └── model.sdf
    │   │   └── resto_waffle/
    │   │       └── model.sdf
    │   ├── resource/
    │   │   └── resto_bot
    │   ├── resto_bot/
    │   │   ├── __init__.py
    │   │   ├── metrics_logger.py
    │   │   ├── order_manager.py
    │   │   ├── pick_points.py
    │   │   ├── send_batches.py
    │   │   └── rute.py
    │   ├── rviz/
    │   │   └── mapping.rviz
    │   ├── worlds/
    │   │   └── restaurant.sdf
    │   ├── package.xml
    │   ├── setup.cfg
    │   └── setup.py
    ├── .gitignore
    ├── README.md
    ├── analyze_experiment.py
    ├── cek_halangan.py
    ├── create_keepout.py
    ├── create_speed_mask.py
    └── experiment_offline.py
```

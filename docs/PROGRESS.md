# Progres RestoBot — 16 Desember 2026

Branch: `final-polish`. Semua bukti ada di [`docs/progress/2026-12-16/`](progress/2026-12-16/).

> **Update 17 Desember 2026:** paket Nav2 + turtlebot3_gazebo sudah terpasang, jadi item yang
> tadinya "gagal di mesin uji / belum dites" diulang dan **lolos** (build, 16 tes pytest,
> `--show-args`, state machine + mode optimal live). Bukti: [`docs/progress/2026-12-17/`](progress/2026-12-17/).
> Panduan demo: [`docs/DEMO.md`](DEMO.md). Penjelasan untuk dosen: [`docs/CARA_KERJA.md`](CARA_KERJA.md).
> Yang masih kurang hanya **screenshot Gazebo/RViz** (butuh GUI, ambil manual — daftar di bawah).

## Status backlog

| Tugas backlog | Status | File bukti |
| :--- | :--- | :--- |
| Parsing `/order` tahan banting (`"--5"`, `"abc"`, `""`, `"3,,5"`, `" 2 , 1 "`) | Selesai | `01_parsing_tahan_banting.txt`, `02_state_machine_pytest.txt` |
| Meja dobel di satu pesanan dilayani sekali | Selesai | `01_parsing_tahan_banting.txt` |
| Mode salah ketik → log error, pakai fifo | Selesai | `01_parsing_tahan_banting.txt` |
| Meja gagal → retry 1×, baru skip | Selesai (tes dummy) | `02_state_machine_pytest.txt` |
| Gagal pulang → retry 1×, lalu `GAGAL_PULANG`, batch berikutnya ditahan | Selesai (tes dummy) | `02_state_machine_pytest.txt` |
| Ctrl+C keluar bersih (order_manager, metrics_logger, send_batches) | Selesai | `01_parsing_tahan_banting.txt` (exit code 0, 0 traceback) |
| `set_initial_pose:=false` untuk restart di luar dapur | Selesai (belum dites di Nav2) | `resto_bot/resto_bot/order_manager.py` |
| Posisi kotak demo tidak menutup titik berhenti meja | Selesai | `05_cek_halangan.txt` |
| `nav2_params.yaml`: keepout_filter dobel, komentar Burger, zona Collision Monitor | Selesai (belum dites di Nav2) | `resto_bot/config/nav2_params.yaml` |
| CSV metrics tidak tertimpa kalau `run_name` sama | Selesai | `01_parsing_tahan_banting.txt` |
| Inovasi #1: mode optimal (brute force, jarak Nav2 / BFS / lurus) | Selesai (jarak BFS teruji; `getPath` Nav2 belum dites) | `03_fifo_vs_optimal_dummy.txt`, `eksperimen/` |
| Inovasi #2: sisip pesanan dinamis + prioritas umur | Selesai (tes dummy + offline) | `04_dynamic_insert_dummy.txt`, `eksperimen/dinamis_seed42.*` |
| Eksperimen FIFO vs optimal seed 42, 10 batch | Selesai **offline dari peta**; versi Gazebo belum | `eksperimen/offline_seed42_*` |
| Eksperimen sisip dinamis false vs true | Selesai **offline dari peta** | `eksperimen/dinamis_seed42.*` |
| README final + dependensi | Selesai | `README.md`, `resto_bot/package.xml` |
| `colcon build` dari clone bersih | Selesai | `06_colcon_build_clean_clone.txt` |
| `ros2 launch ... --show-args` | **Selesai (17 Des)** — jalan penuh setelah Nav2 & turtlebot3_gazebo terpasang | `../2026-12-17/03_show_args.txt` |
| Screenshot Gazebo / RViz | **Belum** — harus diambil manual (lihat di bawah) | — |

## Ringkasan temuan & perbaikan

* **Crash pesanan `"--5"`**: `order_manager` dan `metrics_logger` memakai `str.isdigit()` lalu
  `int()`; `"--5".lstrip('-')` lolos cek tapi `int()` gagal → node mati. Sekarang parsing di
  `rute.baca_pesanan()` memakai `try/except`, dipakai kedua node.
* **Mode optimal belum ada**: dulu hanya fallback ke FIFO. Sekarang brute force semua urutan.
  Hasil di peta: hemat 10,4 % jarak (seed 42), rata-rata 13,2 % di 20 seed lain.
* **Gagal pulang tidak dicek**: dulu robot dianggap sudah di dapur walau navigasi gagal, lalu
  batch berikutnya mulai. Sekarang retry + state `GAGAL_PULANG`.
* **Kotak demo "antara Meja 4 & 6"** ada tepat di titik berhenti Meja 6 → diganti `(-4.30, -1.50)`;
  kotak "antara Meja 3 & 4" hanya 0,35 m dari Meja 3 → diganti `(-4.20, 0.80)`.
* **Collision Monitor**: zona stop (lingkaran 0,1 m) dan slowdown (kotak 0,2 m) lebih kecil dari
  badan waffle (0,31 × 0,34 m), jadi tidak pernah aktif. Sekarang mengikuti ukuran badan + margin.
* **Sisip pesanan tanpa batas kapasitas** (ditemukan saat eksperimen): robot bisa melayani 10
  pesanan dengan hanya 1 kali pulang. `max_meja` sekarang = kapasitas nampan per perjalanan.

## Perintah apt yang masih perlu dijalankan di laptop demo

```bash
sudo apt update
sudo apt install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-turtlebot3-gazebo ros-jazzy-turtlebot3-teleop python3-pil python3-matplotlib
```

## Screenshot yang harus diambil manual

Screenshot tidak diambil otomatis karena Gazebo + Nav2 belum bisa jalan di mesin uji. Simpan di
`docs/progress/2026-12-16/screenshot/`:

| Nama file | Yang harus tampil di layar |
| :--- | :--- |
| `01_gazebo_restoran.png` | Gazebo setelah `bringup.launch.py`: restoran lengkap + robot di depan dapur |
| `02_rviz_peta_keepout.png` | RViz: peta, costmap global dengan area keepout dapur & bar, posisi robot (AMCL) |
| `03_rviz_plan_optimal.png` | RViz saat robot berjalan di mode optimal + terminal dengan baris `[PLAN] fifo ... optimal ...` |
| `04_status_sisip.png` | Terminal `ros2 topic echo /robot_status` yang memperlihatkan `"inserted": [...]` dan `umur_tertua` |
| `05_zigzag_gazebo.png` | Gazebo: kotak zigzag oranye di lorong + robot melewatinya |
| `06_zigzag_rviz.png` | RViz: jalur global memutar mengikuti zigzag |
| `07_collision_monitor.png` | RViz: polygon `polygon_stop` & `polygon_slowdown` (topic dari collision_monitor) di sekitar robot |
| `08_gagal_pulang.png` | (opsional) log `GAGAL PULANG` saat jalan ke dapur ditutup kotak, lalu pulang setelah kotak dihapus |
| `09_grafik_hasil.png` | Grafik `eksperimen/offline_seed42_batches.png` dan `dinamis_seed42.png` dibuka |

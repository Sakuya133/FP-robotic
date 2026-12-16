# Progres 17 Desember 2026 — verifikasi di mesin ber-Nav2

Pada 16 Desember beberapa item tertulis "belum dites di Nav2 / gagal di mesin uji" karena
`nav2_bringup` dan `turtlebot3_gazebo` belum terpasang di mesin saat itu. Hari ini paket sudah
lengkap, jadi langkah-langkah itu diulang dan **lolos**. Bukti di folder ini:

| File | Isi | Menutup item 16 Des |
| :--- | :--- | :--- |
| [`01_cek_lingkungan.txt`](01_cek_lingkungan.txt) | `navigation2`, `nav2_bringup`, `nav2_simple_commander`, `slam_toolbox`, `turtlebot3_gazebo`, `turtlebot3_teleop`, `ros_gz_sim` semua ADA; Pillow + matplotlib OK | "perintah apt masih perlu dijalankan" → sudah terpasang |
| [`02_build_pytest.txt`](02_build_pytest.txt) | `colcon build` sukses + **16 tes pytest lulus** | `colcon build` dari clone bersih |
| [`03_show_args.txt`](03_show_args.txt) | `ros2 launch resto_bot bringup.launch.py --show-args` jalan penuh (semua include Nav2/Gazebo resolve) | "`--show-args` gagal di mesin uji" |
| [`04_order_manager_dummy_optimal.txt`](04_order_manager_dummy_optimal.txt) | order_manager live (mode dummy, optimal): PLAN fifo vs optimal, state machine penuh, parsing tahan banting, exit bersih (0 traceback) | state machine, mode optimal, parsing, Ctrl+C |

## Cuplikan bukti

**Mode optimal benar-benar memilih urutan lebih pendek:**
```
[PLAN] fifo [4, 1, 3, 2] = 16.79 m | optimal [4, 3, 1, 2] = 14.20 m | hemat 2.59 m
```

**Parsing tahan banting (pesanan rusak tidak mematikan node):**
```
[WARN] token pesanan invalid: "--5" (diabaikan)
[WARN] token pesanan invalid: "abc" (diabaikan)
[PLAN] fifo [3, 2] = 9.52 m | optimal [3, 2] = 9.52 m | hemat 0.00 m
```

## Yang MASIH perlu diambil manual

Satu-satunya bukti yang belum ada adalah **screenshot Gazebo + RViz** (butuh layar/GUI; tidak bisa
diambil dari sesi headless). Daftar screenshot yang harus diambil ada di
[`../../PROGRESS.md`](../../PROGRESS.md) bagian "Screenshot yang harus diambil manual".
Simpan hasilnya di `docs/progress/2026-12-17/screenshot/`.

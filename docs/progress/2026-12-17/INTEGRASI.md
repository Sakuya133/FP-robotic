# Hari integrasi & bug bash — 17 Desember 2026

Integrasi penuh di Gazebo belum bisa dijalankan dari sesi ini (butuh GUI). Sebagai gantinya,
dilakukan **integrasi headless** (semua node kecuali Gazebo/Nav2) + **bug bash** pada bagian yang
bisa diuji tanpa simulator. Semua perintah berhasil.

## Yang diuji

| Uji | Perintah | Hasil |
| :--- | :--- | :--- |
| Build bersih | `colcon build` | ✅ sukses |
| Tes otomatis | `pytest test/` | ✅ 16/16 lulus |
| Eksperimen offline (rute + BFS + analyze) | `experiment_offline.py` | ✅ CSV + PNG |
| **Integrasi 3 node** | `order_manager` + `metrics_logger` + `send_batches` bareng | ✅ 2 batch, exit 0, 0 traceback |
| Parsing tahan banting | pesanan `--5, abc, 3,,2` | ✅ warning saja, node hidup |
| Mode optimal | log `[PLAN] fifo … optimal …` | ✅ |
| Keluar bersih | Ctrl+C semua node | ✅ 0 traceback |

Bukti mentah: [`05_integrasi_3node.txt`](05_integrasi_3node.txt).

## 🐛 Bug ditemukan & diperbaiki

**`metrics_logger` menghitung meja terakhir dua kali** (sekali "dilayani", sekali "dilewati").

* **Gejala:** di CSV muncul baris meja terakhir dengan `t_arrive` kosong, dan `n_skipped`
  kelebihan 1 (mis. batch 3 meja: `n_served=3` tapi `n_skipped=1`, jumlahnya 4 > 3).
* **Sebab:** di akhir rute, `order_manager` sempat menerbitkan satu status `DELIVERING` lagi
  dengan meja terakhir sebelum `RETURNING`. `metrics_logger` membuka "visit" baru untuk meja itu,
  lalu menutupnya sebagai "dilewati" saat `RETURNING`.
* **Perbaikan (hanya di `metrics_logger.py`, tidak mengubah perilaku robot):** simpan himpunan
  `served_tables` per batch; jangan buka visit baru untuk meja yang **sudah dilayani** di batch itu.
* **Verifikasi:** integrasi diulang → baris hantu hilang, `n_skipped=0` saat semua meja terlayani,
  16 tes tetap lulus.

## Catatan jujur (batas pengujian)

* `distance` di CSV = `0.000` karena jarak dihitung dari `/odom` yang hanya ada saat Gazebo jalan.
  Angka jarak nyata hanya muncul di eksperimen Gazebo (atau pakai `experiment_offline.py` dari peta).
* Jalur Nav2 (`getPath`, SpeedFilter, KeepoutFilter) belum diuji end-to-end — perlu run Gazebo manual.
  Lihat daftar screenshot di [`../../PROGRESS.md`](../../PROGRESS.md).

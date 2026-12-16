# Cara Kerja RestoBot (untuk menjawab dosen)

Dokumen ini menjelaskan tiga hal yang paling sering ditanya saat demo:
**(1) state machine, (2) mode optimal, (3) sisip pesanan dinamis** — dengan bahasa sederhana,
rumus, dan contoh angka nyata.

---

## 1. State machine order_manager

`order_manager` adalah satu node ROS 2 yang memegang **antrean batch** dan sebuah
**state machine**. Setiap 0,1 detik fungsi `tick()` dipanggil dan memutuskan langkah berikutnya.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> LOADING: ada batch di antrean
    LOADING --> DELIVERING: makanan "dimuat" (load_time)
    DELIVERING --> SERVING: sampai di meja
    SERVING --> DELIVERING: masih ada meja berikutnya
    SERVING --> RETURNING: semua meja selesai
    RETURNING --> IDLE: sampai dapur
    RETURNING --> GAGAL_PULANG: jalan pulang tertutup (setelah retry)
    GAGAL_PULANG --> IDLE: berhasil pulang di percobaan berikutnya
```

* **IDLE** — menunggu. Begitu ada batch, rutenya direncanakan (`plan()`) lalu masuk LOADING.
* **LOADING** — "mengambil makanan" di dapur selama `load_time` detik.
* **DELIVERING** — menyuruh navigator jalan ke meja berikutnya di rute.
* **SERVING** — "menyajikan" selama `serve_time` detik; kalau masih ada meja → DELIVERING lagi,
  kalau habis → RETURNING.
* **RETURNING** — pulang ke dapur. Kalau gagal, **retry 1×**; kalau tetap gagal → **GAGAL_PULANG**
  dan batch berikutnya **ditahan** (robot tidak boleh ambil pesanan baru sebelum sampai dapur).

Navigator ada dua, dipilih parameter `use_nav2`:
* `use_nav2:=false` → **DummyNavigator** (pura-pura jalan `travel_time` detik) — untuk tes tanpa Gazebo.
* `use_nav2:=true` → **Nav2Navigator** (`BasicNavigator`) — navigasi sungguhan di Gazebo.

Bukti alur ini jalan: [`progress/2026-12-17/04_order_manager_dummy_optimal.txt`](progress/2026-12-17/04_order_manager_dummy_optimal.txt).

---

## 2. Mode optimal (inovasi #1)

**Masalah:** kalau meja dilayani persis urutan pesanan (FIFO), robot bisa bolak-balik jauh.

**Ide:** untuk satu batch, coba **semua kemungkinan urutan** meja, pilih yang total jaraknya
`dapur → meja … → dapur` paling kecil.

### Kenapa boleh brute force?

Satu batch dibatasi **maksimal 6 meja** (kapasitas nampan). Jumlah urutan = 6! = **720**.
Komputer menghitung 720 urutan dalam **milidetik**, dan hasilnya **dijamin optimal** — tidak perlu
algoritma heuristik yang rumit. (Kode: `itertools.permutations` di `rute.pilih_urutan_terbaik`.)

### Dari mana angka jaraknya?

Tiga tingkat, dari paling akurat ke paling kasar (otomatis mundur kalau gagal):

1. **`jarak_nav2:=true`** → panjang jalur asli dari planner Nav2 (`BasicNavigator.getPath()`,
   jumlah jarak antar pose di jalur).
2. **Jatuh ke peta** → jalan terpendek di peta occupancy (`maps/*.pgm`) dengan **Dijkstra** pada
   grid 5 cm; dinding & area keepout diperbesar 0,20 m supaya jalur tak menempel tembok.
3. **Terakhir** → jarak garis lurus (Euclid), hanya kalau dua cara di atas gagal.

### Contoh nyata (dari log 17 Des)

Batch `[4, 1, 3, 2]`, peta `tables_dummy`:

```
[PLAN] fifo [4, 1, 3, 2] = 16.79 m | optimal [4, 3, 1, 2] = 14.20 m | hemat 2.59 m
```

→ dengan menukar urutan jadi `4→3→1→2`, robot hemat **2,59 m (15 %)** untuk batch itu saja.
Rata-rata di eksperimen 10 batch: hemat **10,4 %** jarak (seed 42).

---

## 3. Sisip pesanan dinamis + prioritas umur (inovasi #2)

**Masalah:** di restoran ramai, pesanan baru datang saat robot masih di tengah rute. Kalau robot
harus pulang dulu baru ambil pesanan baru, pelanggan menunggu lama.

**Ide:** tiap kali robot selesai SERVING di satu meja, cek antrean. Kalau ada pesanan baru,
**gabungkan mejanya ke sisa rute** (selama total meja dalam satu perjalanan ≤ `max_meja` = 6),
lalu hitung ulang urutannya.

### Rumus biaya (kenapa bukan cuma jarak?)

Kalau hanya mengejar jarak terpendek, pesanan lama bisa terus "disalip" pesanan baru yang
kebetulan searah. Maka biaya rute ditambah **umur pesanan**:

```
biaya = total_jarak  +  lambda_umur × Σ (umur_pesanan tiap meja saat robot tiba di meja itu)

umur_pesanan saat tiba = umur sekarang
                       + (jarak sampai meja itu ÷ kecepatan_robot)
                       + waktu menyajikan meja-meja sebelumnya
```

* `lambda_umur = 0.5` → "1 detik pelanggan menunggu" dihargai setara **0,5 m** jalan tambahan.
  Makin besar `lambda_umur`, makin robot mendahulukan pesanan lama meski agak memutar.
* **Anti-disalip keras:** meja yang pesanannya sudah menunggu ≥ `batas_umur` (120 s) **wajib**
  ditaruh di depan urutan — tidak boleh disalip lagi apa pun jaraknya.
* Meja yang sudah ada di rute tidak dikunjungi dua kali.

### Apa yang dilihat di `/robot_status`

```json
{ "state": "DELIVERING", "table": 7,
  "route": [7, 2, 5], "inserted": [2], "umur_tertua": 83.2, ... }
```

`inserted` = meja yang baru disisipkan di tengah jalan; `umur_tertua` = pesanan paling lama
yang belum dilayani (detik).

### Hasil

Saat pesanan datang tiap 60 detik (restoran ramai), sisip dinamis menurunkan **waktu tunggu
rata-rata dari 842 s → 392 s** dan jumlah pulang-pergi ke dapur dari 10 → 5 (seed 42, offline).
Saat restoran sepi, hasilnya sama dengan tanpa sisip — jadi fitur ini tidak merugikan.

---

## Kenapa semua pakai parameter?

Supaya saat demo, kalau satu fitur bermasalah, bisa **dimatikan tanpa ganti kode**:
`mode:=fifo`, `dynamic_insert:=false`, `jarak_nav2:=false`. Lihat [`DEMO.md`](DEMO.md).

Ini juga penting untuk eksperimen: kita bisa membandingkan FIFO vs optimal, atau sisip on vs off,
hanya dengan menukar satu argumen — variabel lain tetap sama (perbandingan adil).

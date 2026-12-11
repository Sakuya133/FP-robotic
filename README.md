# RestoBot — Autonomous Waiter Robot

Proyek Akhir (Final Project) Mata Kuliah Robotika — Teknik Informatika, Institut Teknologi Sepuluh Nopember (ITS).

## Konsep Proyek

**RestoBot** adalah sistem navigasi otonom berbasis **ROS 2** yang mensimulasikan robot pelayan restoran menggunakan platform **TurtleBot3 Waffle** (`resto_waffle`) pada lingkungan simulasi **Gazebo**. Proyek ini mengadopsi topik **Autonomous Navigation** dengan alur kerja:

1. **Pemetaan Ruangan (SLAM)**: Membangun peta digital area restoran (`restaurant.pgm` & `restaurant.yaml`) yang mencakup dapur, lorong, dan area meja pelanggan menggunakan **SLAM Toolbox**.
2. **Navigasi Otonom (Nav2)**: Menggerakkan robot secara otonom dari area dapur menuju titik koordinat meja pelanggan (`tables.yaml`) sambil menghindari rintangan dinamis maupun statis.
3. **Manajemen Pesanan & Pengantaran**: Mengatur antrean tujuan meja secara satuan maupun *batch* menggunakan node Python kustom (`order_manager.py`, `send_batches.py`, `pick_points.py`, dan `metrics_logger.py`).

---

## Anggota Kelompok & Peran

| Nama | NRP | Peran |
| :--- | :--- | :--- |
| Maleka Ghaniya | 5025241189 | - |
| Jorell Ramos Sinaga | 5025241202 | - |
| Denzel Daniels | 5025241228 | - |
| Ida Bagus Gde Dimas Sutha Maha | 5025241218 | - |
| Mayandra Suhaira Frisiandi | 5025241240 | - |
| M. Haziq Ridwan Parsa | 5025251053 | - |

---

## Versi ROS & Gazebo

* **Lingkungan**: Terminal Linux / Ubuntu (`22.04 LTS` atau `24.04 LTS` — native, WSL2, atau VM)
* **ROS 2**: Humble Hawksbill / Jazzy Jalisco
* **Simulator**: Gazebo Sim (Harmonic / Fortress) via `ros_gz`
* **Stack Navigasi**: Nav2 & SLAM Toolbox

---

## Perintah Install

1. **Install paket dependensi ROS 2 (ganti `<distro>` dengan `humble` atau `jazzy`):**
   ```bash
   sudo apt update
   sudo apt install -y \
     ros-<distro>-navigation2 \
     ros-<distro>-nav2-bringup \
     ros-<distro>-slam-toolbox \
     ros-<distro>-ros-gz \
     ros-<distro>-turtlebot3* \
     ros-<distro>-rviz2 \
     python3-colcon-common-extensions \
     python3-yaml

2. **Buat workspace ROS 2 dan clone repositori:**

```
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <URL_REPO_GITHUB> FP-robotic
```

3. **Install dependensi paket menggunakan rosdep:**
```
cd ~/ros2_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

4. **Build workspace dengan colcon:**
```
cd ~/ros2_ws
colcon build --symlink-install
```

5. **Source environment workspace:**
```
source ~/ros2_ws/install/setup.bash
```

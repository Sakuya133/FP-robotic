# Arsitektur RestoBot — Node & Topic

Diagram ini menunjukkan node ROS 2 yang berjalan saat `bringup.launch.py` dan topic yang
menghubungkannya. Dibuat dari kode (`order_manager.py`, `metrics_logger.py`, `send_batches.py`,
`bringup.launch.py`, `nav2_params.yaml`).

## Graf node & topic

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

## Ringkasan node

| Node | Peran | Subscribe | Publish |
| :--- | :--- | :--- | :--- |
| `send_batches` | kirim 10 batch pesanan acak (seed tetap) | `/robot_status` | `/order` |
| `order_manager` | antrean + state machine + mode optimal + sisip dinamis; navigasi lewat `BasicNavigator` | `/order`, `/clock` | `/robot_status` |
| `metrics_logger` | catat jarak & waktu per state ke CSV | `/robot_status`, `/order`, `/odom` | — |
| Nav2 (`bt_navigator`, `planner_server`, `controller_server`, `amcl`, `map_server`) | rencana jalur + kendali gerak + lokalisasi | `/scan`, `/map`, TF | `/cmd_vel`, jalur |
| mask + `costmap_filter_info_server` | area **keepout** (dapur/bar) & **speed zone** (pintu/meja) | — | `filter_info`, `mask` |
| `ros_gz_bridge` | jembatan ROS ↔ Gazebo | ROS `/cmd_vel` | `/scan`, `/odom`, `/clock`, `/tf` |

## Alur satu pesanan (ringkas)

1. `send_batches` / CLI mengirim `/order` (mis. `"3,5,1"`).
2. `order_manager` memasukkannya ke antrean, lalu `plan()` menyusun rute (FIFO atau optimal).
3. Untuk tiap meja, `order_manager` memanggil `BasicNavigator.goToPose()` → Nav2 merencanakan
   jalur (`planner_server`) dan menyetir robot (`controller_server`) menghindari halangan
   (costmap + keepout + speed filter), perintah akhir keluar sebagai `/cmd_vel` ke Gazebo.
4. `amcl` menjaga perkiraan posisi robot dari `/scan` + `/map`.
5. `order_manager` menerbitkan `/robot_status` tiap detik; `metrics_logger` mencatatnya + `/odom`
   ke CSV untuk eksperimen.

> Diagram state machine `order_manager` (IDLE → LOADING → … → RETURNING) ada di
> [`CARA_KERJA.md`](CARA_KERJA.md).

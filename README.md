# Arena ARCh 2026: workspace simulasi (ROS 2 Humble + Gazebo Harmonic)

| Package | Isi |
|---|---|
| [`src/arch_arena`](src/arch_arena) | Arena lomba ARCh 2025 dari scan LiDAR (terrain, dinding, 4 prop) + launch Gazebo |
| [`src/arch_excavation_arena`](src/arch_excavation_arena) | Arena Excavation & Autonomy Task ARCh 2027 (task ke-4), dihasilkan dari satu file config + launch dengan rover dan kamera depan |
| [`src/arch_task4_autonomy`](src/arch_task4_autonomy) | Fase otonom task ke-4 di arena itu: FAST-LIO, Nav2, misi, dan wasit, dengan satu perintah launch |
| [`src/rover_steering_v1`](src/rover_steering_v1) | Rover Steering v1 (ekspor SolidWorks) + URDF Gazebo differential drive + launch spawn ke arena |
| [`src/FAST_LIO_ROS2`](src/FAST_LIO_ROS2), [`src/livox_ros_driver2`](src/livox_ros_driver2) | Lokalisasi LiDAR-IMU dan format pesan Livox, disalin dari `rover_base` |

## Build

Butuh Gazebo Harmonic dan `ros_gz` versi Harmonic (paket `ros-humble-ros-gz` biasa dibuat
untuk Fortress dan tidak cocok): `gz-harmonic` dan `ros-humble-ros-gzharmonic` dari
packages.osrfoundation.org.

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash        # juga mengisi GZ_SIM_RESOURCE_PATH (folder model dan mesh)
```

## Menjalankan

```bash
# arena + rover (default spawn x=10 y=-10, menghadap +x)
ros2 launch rover_steering_v1 gazebo_arena.launch.py
ros2 launch rover_steering_v1 gazebo_arena.launch.py gui:=false x:=5 y:=-8 yaw:=1.57

# menggerakkan rover (terminal lain)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.3}}"

# arena saja
ros2 launch arch_arena arch_arena.launch.py
```

## Antarmuka rover

| Topik / frame | Keterangan |
|---|---|
| `/cmd_vel` (`geometry_msgs/Twist`) | masukan: `linear.x` (m/s), `angular.z` (rad/s) |
| `/odom` (`nav_msgs/Odometry`) | pose **ground truth** dalam koordinat world (`odom` → `base_footprint`), tanpa drift |
| `/joint_states` | posisi/kecepatan 4 roda |
| `/tf`, `/robot_description` | `odom` → `base_footprint` dari Gazebo, sisanya dari `robot_state_publisher` (`use_sim_time`) |
| `/clock` | waktu simulasi |
| `/wheel_odom` (hanya topik Gazebo) | odometri dari putaran roda; galat yaw sekitar 8% saat putar di tempat. Tambahkan ke `ros_gz_bridge` untuk menguji odometri yang realistis |
| frame | `odom` → `base_footprint` (di tanah) → `base_link` (pelat atas, +0,515 m) → `steerN_link` → `wheelN_link` |

Model Gazebo ada di `src/rover_steering_v1/urdf/rover_gazebo.urdf.xacro`. File URDF hasil
ekspor SolidWorks tidak diubah. Pengaturan untuk simulasi:

- **Differential drive 4 roda (skid-steer)**: joint steering dikunci lurus (`fixed`). Roda
  kiri adalah 1 dan 2, roda kanan 3 dan 4. Sumbu roda diseragamkan karena di hasil ekspor
  wheel2 dan wheel4 berputar terbalik.
- **Collision sederhana**: silinder untuk roda (r 0,1412 m, lebar 0,165 m) dan box untuk
  bodi. Mesh asli hanya dipakai untuk tampilan.
- **Gesekan ban**: longitudinal 1,0, lateral 0,5, dengan `fdir1` = sumbu roda supaya
  kedua nilai itu mengikuti arah roda. Gesekan lateral yang lebih rendah diperlukan agar
  rover bisa berbelok di tempat (jarak roda depan–belakang ≈ jarak kiri–kanan).
- **Torsi roda maks. 20 Nm** (argumen launch `max_wheel_torque`). Nilai `effort` 4,33 Nm di
  URDF ekspor **tidak cukup**: dengan massa rover 42,6 kg (sudah dipastikan sesuai rover
  asli) rover bisa maju tetapi tidak bisa berbelok di tempat.

Hasil uji di arena (Harmonic, 20 Nm): maju 0,50/0,5 m/s, mundur 0,30/0,3 m/s, belok di
tempat 0,44–0,48/0,5 rad/s, berhenti meluncur 3 cm, real-time factor 1,0.

**Rover tidak berputar tepat di porosnya.** Saat putar di tempat selama 7 detik, pusatnya
bergeser 0,1–0,4 m di arena dan 0,7 m di lantai rata. Gazebo Classic memberi hasil yang
sama (0,1–0,45 m dan 0,72 m).

## Dimensi rover (dihitung dari mesh URDF)

| | |
|---|---|
| Panjang × lebar × tinggi total | 1,128 × 1,010 × 0,515 m |
| Bodi (`base_link`) | 0,974 × 0,922 × 0,231 m |
| Roda | diameter 0,282 m, lebar 0,165 m |
| Wheelbase (depan–belakang) / track (pusat roda kiri–kanan) | 0,850 m / 0,862 m |
| Ground clearance bawah bodi / bawah motor hub roda | 0,315 m / 0,071 m |
| Massa total | 42,65 kg |

## Data mentah

Point cloud dan STL prop asli dari komunitas lomba tidak disertakan. Lihat
[`src/arch_arena/README.md`](src/arch_arena/README.md) untuk membangun ulang arena.

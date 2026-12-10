# Arena ARCh 2026: workspace simulasi (ROS 2 Humble + Gazebo Classic 11)

| Package | Isi |
|---|---|
| [`src/arch_arena`](src/arch_arena) | Arena lomba ARCh 2025 dari scan LiDAR (terrain, dinding, 4 prop) + launch Gazebo |
| [`src/rover_steering_v1`](src/rover_steering_v1) | Rover Steering v1 (ekspor SolidWorks) + URDF Gazebo differential drive + launch spawn ke arena |

## Build

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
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
| `/odom` (`nav_msgs/Odometry`) | odometri dari plugin diff_drive (`odom` → `base_footprint`) |
| `/joint_states` | posisi/kecepatan 4 roda |
| `/tf`, `/robot_description` | dari `robot_state_publisher` (`use_sim_time`) |
| frame | `odom` → `base_footprint` (di tanah) → `base_link` (pelat atas, +0,515 m) → `steerN_link` → `wheelN_link` |

Model Gazebo ada di `src/rover_steering_v1/urdf/rover_gazebo.urdf.xacro`. File URDF hasil
ekspor SolidWorks tidak diubah. Pengaturan untuk simulasi:

- **Differential drive 4 roda (skid-steer)**: joint steering dikunci lurus (`fixed`). Roda
  kiri adalah 1 dan 2, roda kanan 3 dan 4. Sumbu roda diseragamkan karena di hasil ekspor
  wheel2 dan wheel4 berputar terbalik.
- **Collision sederhana**: silinder untuk roda (r 0,1412 m, lebar 0,165 m) dan box untuk
  bodi. Mesh asli hanya dipakai untuk tampilan.
- **Gesekan ban**: longitudinal 1,0, lateral 0,5, dengan `fdir1` = sumbu roda. Tanpa
  `fdir1`, ODE memberi gesekan berbeda pada roda diagonal, dan karena jarak roda
  depan–belakang ≈ jarak kiri–kanan, rover tidak bisa berbelok di tempat.
- **Torsi roda maks. 20 Nm** (argumen launch `max_wheel_torque`). Nilai `effort` 4,33 Nm di
  URDF ekspor **tidak cukup**: dengan massa rover 42,6 kg (sudah dipastikan sesuai rover
  asli) rover tidak bisa berbelok dan meluncur di turunan.

Hasil uji di arena (20 Nm): maju 0,49/0,5 m/s, mundur 0,28/0,3 m/s, belok di tempat
0,46/0,5 rad/s, berhenti meluncur 4 cm.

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

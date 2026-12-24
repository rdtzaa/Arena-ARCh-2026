# Arena ARCh 2025 untuk Gazebo Harmonic

Arena dibangun dari hasil scan LiDAR `ARCh_2025_1_3m.ply` dan prop STL lomba
menggunakan `tools/build_arena.py`. Ini package ROS 2 `arch_arena` di workspace ini
(lihat README di root workspace untuk build).

## Menjalankan

```bash
# ROS 2 Humble (setelah colcon build + source install/setup.bash)
ros2 launch arch_arena arch_arena.launch.py              # dengan GUI
ros2 launch arch_arena arch_arena.launch.py gui:=false   # headless

# Tanpa ROS (Gazebo saja), dari folder package ini
./run_arena.sh
```

Path model diatur otomatis saat `install/setup.bash` di-source (`hooks/arch_arena.dsv`).
Kalau world dibuka dengan cara lain, tambahkan folder `models/` package ini ke `GZ_SIM_RESOURCE_PATH`.
World sudah memuat plugin Sensors, Imu, dan Contact, jadi kamera, lidar, IMU, dan sensor
kontak di robot langsung bekerja.

## Isi

| Path | Isi |
|---|---|
| `worlds/arch_arena.world` | World: arena + 4 prop + matahari + lantai pengaman di luar arena |
| `models/arch_arena` | Terrain: visual OBJ bertekstur (10 cm, 410k segitiga), collision STL (20 cm, 102k segitiga), dinding batas berupa box |
| `models/arch_lander`, `arch_solar_array`, `arch_processing_plant`, `arch_comms_tower` | Prop dari STL lomba, sudah dikonversi ke meter dengan origin di tengah-bawah |

## Koordinat

Koordinat **sama persis dengan point cloud** (meter, z ke atas). Lapangan kira-kira
x −34,2 … 33,9 m dan y −15,2 … 13 m, dengan lantai di z ≈ −0,35 … 0,1 m.
Spawn robot di z ≈ 0,3 m (misalnya `-x 0 -y -12 -z 0.3`).

| Objek | x | y | yaw |
|---|---|---|---|
| Lander | −6,60 | −3,10 | 169,5° |
| Solar Array | 20,05 | −3,75 | 65,8° |
| Processing Plant | −22,50 | 4,60 | 209,8° |
| Comms Tower | −9,60 | 5,35 | 219,5° |
| Pintu masuk (dinding bawah, y ≈ −15,3) | −5,8 … −3,5 dan 3,7 … 5,4 | | |

Pose prop diperkirakan otomatis dengan mencocokkan footprint STL dengan scan.

## Batasan

- **Terrain 2,5D**: satu ketinggian per sel 10 cm. Kawah, gundukan, parit, dan batu
  terekam dengan baik, tetapi bagian yang menggantung (overhang) akan menjadi padat.
- **Scan dipotong di ±3 m**, tetapi tidak ada bagian lapangan yang lebih tinggi dari itu
  selain prop, dan prop memakai STL lengkap.
- **Objek yang dihapus dari scan**: prop (diganti dengan STL), dinding (diganti dengan box),
  semua yang berada di luar dinding (tribun, kontainer), noise LiDAR, dan 26 objek
  setinggi ±1,3–1,8 m di tepi lapangan yang tampaknya orang. Kalau ternyata ada yang
  merupakan tiang asli, set `REMOVE_PEOPLE = False` di `tools/build_arena.py`.
- **Sisi atas lapangan (y ≈ 13) terbuka**, karena memang tidak ada dinding di scan. Di luar
  terrain ada bidang datar di z ≈ −0,41 supaya robot tidak jatuh tanpa batas.

## Membangun ulang

Data mentah (point cloud `ARCh_2025_1_3m.ply` dan folder `Props/` berisi
`LANDER.stl`, `SOLAR ARRAY.stl`, `PROCESSING PLANT.stl`, `COMMS TOWER.stl`) **tidak
disertakan di repo ini**. Ambil dari komunitas lomba, lalu berikan path-nya sebagai
argumen. Jalankan dari folder package ini (`src/arch_arena`); hasil build menimpa
`models/` dan `worlds/` di sini.

```bash
python3 -I tools/build_arena.py <path>/ARCh_2025_1_3m.ply <path>/Props .
python3 -I tools/verify.py <path>/ARCh_2025_1_3m.ply <path>/Props . /tmp/out   # hillshade + overlay prop
```

Parameter (resolusi, area crop, dinding, filter orang) ada di bagian atas
`tools/build_arena.py`. Proses build hanya butuh numpy, scipy, OpenCV, dan sekitar 5 detik.

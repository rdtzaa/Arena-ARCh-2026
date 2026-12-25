# Fase otonom Excavation & Autonomy Task ARCh 2027 di Gazebo

Satu perintah menjalankan arena, rover, lokalisasi FAST-LIO, Nav2, dan misi tanpa operator
(rule 12.5). Arenanya dari [`arch_excavation_arena`](../arch_excavation_arena), rovernya dari
[`rover_steering_v1`](../rover_steering_v1); kedua package itu tidak diubah.

> **Gali dan timbun masih placeholder.** Rover belum punya alat gali dan regolith di simulasi
> kaku, jadi rover hanya berhenti 10 detik. Activity 1 dan 2 (keluar start zone, melewati OZ ke
> RAZ) benar-benar dijalankan. **Activity 3 dan 4 belum tercapai.**

## Menjalankan

```bash
# dari root workspace
colcon build --symlink-install && source install/setup.bash

ros2 launch arch_task4_autonomy task4.launch.py                                  # start_raz, Mid-360
ros2 launch arch_task4_autonomy task4.launch.py layout:=start_bcz lidar:=vlp16
ros2 launch arch_task4_autonomy task4.launch.py gui:=false rviz:=false exit_when_done:=true
```

Misi mulai sendiri setelah lokalisasi dan Nav2 siap. Di akhir, node wasit mencetak penilaiannya.

| Argumen | Bawaan | Isi |
|---|---|---|
| `layout` | `start_raz` | `start_raz` atau `start_bcz` |
| `lidar` | `mid360` | `mid360` atau `vlp16` |
| `lidar_x`, `lidar_height`, `lidar_pitch` | dari `config/sensors.yaml` | posisi (m) dan kemiringan (rad, positif = menunduk) |
| `gui`, `rviz` | `true` | jendela Gazebo dan RViz (`rviz/task4.rviz`) |
| `autonomy`, `referee` | `true` | Nav2 + misi, dan wasit |
| `result_file`, `exit_when_done` | kosong, `false` | penilaian sebagai JSON, lalu tutup semuanya |
| `arena_dir` | kosong | folder arena lain, misalnya dari `tools/random_rocks.py` |

Dependensi: Nav2, `ros_gz` versi Harmonic, dan Livox-SDK2 di `/usr/local/lib`.
`livox_ros_driver2` butuh argumen CMake khusus; argumen itu ada di `colcon.pkg` package tersebut,
jadi `colcon build` biasa sudah cukup.

## Misi

- **`start_bcz`**: keluar start zone, lewati OZ ke RAZ, gali, lewati OZ lagi, berhenti menghadap
  BCZ, timbun.
- **`start_raz`**: keluar start zone, gali di RAZ, lewati OZ, berhenti menghadap BCZ, timbun, lalu
  kembali lewat OZ ke RAZ.

Semua tujuan dihitung dari batas zona di peta. Rover berhenti menggali di tengah lingkaran kosong
terbesar di RAZ, dan berhenti menimbun dengan muka 0,25 m dari BCZ. Kalau tujuan pertama ada di depan, rover maju lurus keluar start
zone dulu supaya tidak berputar di dekat dinding. Tiap tujuan dicapai dalam dua tahap: Nav2 mengejar posisinya, lalu rover berputar di tempat. Putaran menggeser pusat rover,
karena itu posisinya diperiksa lagi sebelum bekerja.

**Mengganti placeholder:** buat node yang melayani action `/excavator/dig` dan `/excavator/dump`
(`arch_task4_autonomy/action/ToolTask`), lalu hapus `excavator_placeholder.py` dari launch. Kode misi
tidak perlu diubah.

## Node

```mermaid
flowchart LR
  subgraph gz[Gazebo]
    L[LiDAR] & I[IMU 200 Hz] & D[DiffDrive]
    GT[pose sebenarnya]
    C[contact sensor]
  end
  L & I --> A[sensor_adapter] --> F[FAST-LIO]
  F -- /cloud_registered_body --> O[obstacle_map_node]
  F -- TF --> O & N[Nav2] & M[mission_node] & T[odom_twist_node]
  T -- /odom_nav --> N
  O -- /obstacle_map --> N & M
  P[(peta: arena, zona, start)] --> O & M
  M -- navigate, spin, drive, backup --> N -- /cmd_vel --> D
  M -- dig, dump --> E[excavator_placeholder]
  GT -- /ground_truth/odom --> R[referee]
  C -- /arena/contacts --> R
  M -- /mission/state --> R
```

| Node | Tugas |
|---|---|
| `sensor_adapter` | mengubah data Gazebo ke format driver asli: `CustomMsg` untuk Mid-360, `PointCloud2` dengan `time` dan `ring` untuk VLP-16. Orientasi IMU dibuang |
| `fastlio_mapping` | lokalisasi dari LiDAR dan IMU |
| `obstacle_map_node` | menandai batu dan tongkat di grid 5 cm dan mengingatnya setelah keluar dari pandangan. Tinggi diukur dari tanah di sekitar tiap kotak, jadi gundukan landai tidak dianggap batu |
| `odom_twist_node` | kecepatan dari TF, karena twist FAST-LIO selalu nol (dari `robot_nav`) |
| `mission_node` | urutan misi |
| `referee` | menilai dari pose sebenarnya; satu-satunya node yang membacanya |
| `nav2_startup` | mengaktifkan Nav2 dan mengulang permintaan yang tidak terjawab; menggantikan `nav2_lifecycle_manager`, yang bisa menunggu selamanya |
| `clock_throttle` | `/clock` 100 Hz untuk node Python, supaya beban CPU ringan |

Stack otonom tidak memakai GPS, magnetometer, orientasi IMU, atau pose sebenarnya (rule 3.13, 3.14).
Launch memberinya salinan peta tanpa batu dan kawah.

## TF

```
map ──(tetap, identitas)── odom ──(tetap, pose start)── camera_init ──(FAST-LIO)── body
     body ──(tetap, pemasangan sensor)── base_footprint ── base_link, roda, lidar_link, imu_link
```

`map` sama dengan koordinat arena. FAST-LIO memulai `camera_init` di pose awal IMU, jadi frame itu
dipasang di pose start dari peta. Akibatnya, **rover asli harus ditaruh tepat di pose start itu**:
selisih penempatan langsung menjadi galat lokalisasi. Koreksi `map`→`odom` dengan AprilTag tidak
dibuat, karena galat FAST-LIO di simulasi sudah jauh di bawah batas 0,20 m.

## Verifikasi

```bash
./src/arch_task4_autonomy/verify.sh       # sekitar 8 menit, tiga simulasi sekaligus
```

Exit code 0 hanya kalau semuanya lolos, tanpa pengulangan untuk run yang gagal:

1. `colcon build`; di semua run hanya wasit yang membaca `/ground_truth/odom` dan
   `/arena/contacts`; peta untuk stack otonom tidak berisi batu dan kawah.
2. Mid-360 tiga kali berturut-turut di tiap layout, dan VLP-16 satu kali di tiap layout.
3. Tiap run: seluruh footprint keluar start zone dan bebas dari OZ di tiap tujuan, muka rover
   maksimal 0,5 m dari BCZ, 0 sentuhan, tidak keluar arena, kurang dari 35 menit.
4. Galat lokalisasi sepanjang run maksimal 0,20 m dan 5°.
5. Misi selesai dengan posisi batu lain (seed 2029), yang tidak dijalankan selama tuning.
6. Misi selesai di tanah bergelombang 12 cm (titik terendah ke tertinggi).

Sebagai kontrol, satu run sengaja menabrak batu, dan wasit harus menggagalkannya.

### Hasil terakhir

Ditulis oleh `verify.sh`. "Batu terdekat" dihitung dari lingkaran sebesar ukuran batu, jadi sedikit
lebih kecil dari jarak sebenarnya.

<!-- results:begin -->
| Run | Hasil | Waktu simulasi | Muka ke BCZ | Galat posisi maks. | Galat arah maks. | Sentuhan | Batu terdekat | Dinding terdekat | Roda masuk kawah |
|---|---|---|---|---|---|---|---|---|---|
| start_raz mid360 #1 | lolos | 112 s | 0,20 m | 0,084 m | 0,85° | 0 | 0,23 m | 0,28 m | 0 |
| start_raz mid360 #2 | lolos | 128 s | 0,19 m | 0,072 m | 0,84° | 0 | 0,27 m | 0,28 m | 0 |
| start_raz mid360 #3 | lolos | 116 s | 0,18 m | 0,099 m | 1,24° | 0 | 0,26 m | 0,28 m | 0 |
| start_bcz mid360 #1 | lolos | 104 s | 0,23 m | 0,037 m | 0,64° | 0 | 0,19 m | 0,40 m | 0 |
| start_bcz mid360 #2 | lolos | 102 s | 0,23 m | 0,044 m | 0,84° | 0 | 0,32 m | 0,40 m | 0 |
| start_bcz mid360 #3 | lolos | 104 s | 0,22 m | 0,055 m | 0,67° | 0 | 0,22 m | 0,39 m | 0 |
| start_bcz mid360, gelombang 12 cm | lolos | 105 s | 0,23 m | 0,086 m | 0,60° | 0 | 0,33 m | 0,30 m | 0 |
| start_raz vlp16 | lolos | 116 s | 0,25 m | 0,090 m | 0,56° | 0 | 0,25 m | 0,25 m | 0 |
| start_bcz vlp16 | lolos | 104 s | 0,21 m | 0,095 m | 0,78° | 0 | 0,40 m | 0,37 m | 0 |
| start_raz mid360, batu lain | lolos | 131 s | 0,20 m | 0,055 m | 0,76° | 0 | 0,13 m | 0,28 m | 0 |
<!-- results:end -->

### Tanah bergelombang dan licin

```bash
python3 tools/rough_terrain.py --waves 0.12 --friction 0.5 --layout start_raz --out /tmp/rough
ros2 launch arch_task4_autonomy task4.launch.py layout:=start_raz arena_dir:=/tmp/rough
```

Satu run per kondisi, Mid-360, bukit berjarak sekitar 1 m. Gesekan normal arena 0,8.

| Kondisi | Hasil |
|---|---|
| Gelombang 1, 2, 3, 5, dan 8 cm | lolos (diuji dengan deteksi tanah versi pertama) |
| Gelombang 12 dan 16 cm | lolos setelah tanah dihitung per area; sebelumnya gagal karena gundukan terbaca sebagai batu |
| Gesekan 0,5, 0,3, dan 0,2 | lolos (diuji dengan versi pertama) |
| Gelombang 3 cm dan gesekan 0,4 | lolos |

Tanahnya tetap kaku. Roda ambles, pasir yang terseret saat rover berputar, dan debu tidak teruji di sini.

## Asumsi

| Nilai | Dipakai | Dasar |
|---|---|---|
| Posisi LiDAR | 0,20 m di depan pusat rover, tinggi 0,70 m | di atas pelat atas (0,515 m) |
| Kemiringan Mid-360 | 0,60 rad (34°) menunduk | FOV bawahnya −7°; dengan ini tanah terlihat mulai 0,8 m di depan LiDAR. Pada 0,40 rad, pitch FAST-LIO meleset sampai 6° di dekat dinding |
| Kemiringan VLP-16 | 0,20 rad (11°) menunduk | batu dekat terlihat dan empat ring tetap mengenai dinding ujung |
| IMU | 200 Hz, derau 0,002 rad/s dan 0,02 m/s² per sampel | IMU MEMS kecil |
| Posisi IMU terhadap LiDAR | Mid-360: IMU internalnya (dari config FAST-LIO); VLP-16: 8 cm di bawahnya | – |
| Jarak muka ke BCZ | 0,25 m | cek mensyaratkan ≤ 0,5 m |
| Lama gali dan timbun | 10 s | placeholder |
| Kecepatan | 0,25 m/s maju, 0,4 rad/s berputar | `config/nav2_params.yaml` |
| Pose start | tepat seperti di peta | rule 12.4.3 |

Nilai arena (zona, start zone, batu, tag) dan statusnya ada di README `arch_excavation_arena`.

## Beda simulasi dengan rover asli

- **Scan diambil sesaat.** Gazebo tidak memberi waktu per titik, jadi distorsi gerak yang harus
  dikoreksi FAST-LIO tidak teruji.
- **Pola Mid-360 disederhanakan** menjadi grid 360 × 56. Pola aslinya tidak berulang dan makin rapat
  saat rover diam.
- **Sambungan render dibuang.** Gazebo menghasilkan titik palsu di azimut −45° dan −135°, dan
  `sensor_adapter` membuang kolom itu. Di rover asli node ini tidak dipakai.
- **Lingkungan bersih**: tidak ada debu, pantulan, getaran, orang, atau benda di luar dinding.
  Regolith kaku, jadi roda tidak ambles atau slip seperti aslinya.
- **IMU tanpa bias yang berubah**, dan sinkron sempurna dengan LiDAR.
- **Satuan akselerasi** dalam m/s². Driver Livox mengirim dalam g; FAST-LIO menormalkan keduanya.
- **Kawah tidak dihindari.** Roda yang masuk kawah hanya dihitung wasit.

## Package pihak ketiga

`src/FAST_LIO_ROS2` (GPL-2.0) dan `src/livox_ros_driver2` (MIT) disalin dari `rover_base` tanpa `.git`,
dengan LICENSE-nya. Folder `FAST_LIO_ROS2/doc` (GIF dan PDF, sekitar 100 MB) tidak ikut di git. Kodenya tidak diubah; hanya `livox_ros_driver2/colcon.pkg` yang ditambahkan.
Config FAST-LIO untuk arena ini ada di `config/fast_lio_*.yaml`, dengan alasan tiap perubahan dari
nilai bawaannya. `config/nav2_params.yaml` dan `odom_twist_node.py` berasal dari `robot_nav`.

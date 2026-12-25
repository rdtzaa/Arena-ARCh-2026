# Arena Excavation & Autonomy Task ARCh 2027 untuk Gazebo Harmonic

Arena dalam ruangan untuk task ke-4 (rule 8.4 dan 12), dipakai untuk menguji navigasi otonom
Rover Steering v1 sebelum lomba. Layout resmi baru keluar di participant handbook sekitar
sebulan sebelum lomba (rule 8.4.6). Karena itu seluruh arena dihasilkan dari satu file,
[`config/arena.yaml`](config/arena.yaml), dan nilai yang tidak disebut rules ditandai sebagai
asumsi.

| `start_raz` (default) | `start_bcz` |
|---|---|
| ![](docs/start_raz_perspective.jpg) | ![](docs/start_bcz_perspective.jpg) |
| ![](docs/start_raz_top.jpg) | ![](docs/start_bcz_top.jpg) |

Garis dan tulisan di gambar ditambahkan setelah render. Di dalam world tidak ada penanda batas
zona, karena rules hanya menyebut tongkat di sekeliling BCZ.

Rules bertentangan soal posisi start, jadi ada dua layout:

- **`start_raz`**: start di dalam RAZ, sesuai rule 12.4.1 dan Figure 8.1.
- **`start_bcz`**: start di sisi BCZ, sesuai rule 12.7.1 (rover melewati OZ menuju RAZ).

Dinding, batu, kawah, tongkat, dan tag di kedua layout sama. Yang berbeda hanya start zone dan
arah hadap rover.

## Menjalankan

```bash
# dari root workspace, setelah colcon build --symlink-install dan source install/setup.bash
ros2 launch arch_excavation_arena excavation_arena.launch.py                     # start_raz + rover + GUI
ros2 launch arch_excavation_arena excavation_arena.launch.py layout:=start_bcz
ros2 launch arch_excavation_arena excavation_arena.launch.py gui:=false camera_height:=0.6
ros2 launch arch_excavation_arena excavation_arena.launch.py rover:=false        # arena saja

# menjalankan rover lewat beberapa titik (x,y dalam koordinat world), dikoreksi dari /odom
ros2 run arch_excavation_arena drive_waypoints.py 4.96,2.16 6.50,1.76 7.55,1.76
```

Argumen lain: `x`, `y`, `z`, `yaw` (bawaannya tengah start zone), `camera_pitch`,
`max_wheel_torque`, `wheel_mu_lateral`, `verbose`.

`drive_waypoints.py` hanya mengikuti garis dan tidak menghindari rintangan. Script ini dipakai
untuk pengujian, bukan pengganti stack navigasi.

### Topik

`/cmd_vel`, `/odom` (ground truth), `/tf`, `/joint_states`, dan `/clock` sama seperti di
`rover_steering_v1`. Yang baru:

| Topik | Isi |
|---|---|
| `/camera/image_raw`, `/camera/camera_info` | kamera depan, frame `camera_optical_frame`. Gazebo baru merender kalau ada node yang subscribe |
| `/arena/contacts` (`ros_gz_interfaces/Contacts`) | sentuhan dengan dinding, batu, atau tongkat. Diam selama tidak ada sentuhan, jadi bisa dipakai untuk menghitung penalti tabrakan (rule 12.5.2.5) |

## Koordinat dan pose tag

Satuan meter. x = 0 di dinding ujung RAZ dan membesar ke arah BCZ, y = 0 di dinding kanan
(dilihat dari RAZ ke BCZ), z = 0 di permukaan regolith. Frame `odom` sama dengan koordinat ini.

Tag36h11, sisi kotak hitam 0,20 m, papan putih 0,25 m. Tabel ini ditulis ulang oleh generator:

<!-- tags:begin -->
| ID | Dinding | x (m) | y (m) | z (m) | Menghadap (yaw) |
|---|---|---|---|---|---|
| 0 | `bcz_end` | 10,00 | 1,00 | 0,45 | −x (180°) |
| 1 | `bcz_end` | 10,00 | 2,40 | 0,45 | −x (180°) |
| 2 | `left` | 8,10 | 4,00 | 0,45 | −y (−90°) |
| 3 | `left` | 5,00 | 4,00 | 0,45 | −y (−90°) |
| 4 | `left` | 1,70 | 4,00 | 0,45 | −y (−90°) |
| 5 | `raz_end` | 0,00 | 2,40 | 0,45 | +x (0°) |
| 6 | `raz_end` | 0,00 | 1,00 | 0,45 | +x (0°) |
| 7 | `right` | 1,70 | 0,00 | 0,45 | +y (90°) |
| 8 | `right` | 5,00 | 0,00 | 0,45 | +y (90°) |
| 9 | `right` | 8,30 | 0,00 | 0,45 | +y (90°) |
<!-- tags:end -->

Pose adalah titik tengah tag, dan yaw adalah arah permukaan tag menghadap. Data yang sama,
beserta batas zona, pose spawn, batu, dan kawah, ada di `worlds/<layout>.yaml` untuk dibaca
program. Tag terpasang tegak menurut library AprilTag asli (`apriltag_ros`). OpenCV menyimpan
family ini terbalik 180°, jadi sudut pertama dari `cv2.aruco` adalah sudut kanan bawah.

## Mengubah layout

1. Ubah `config/arena.yaml`. Panjang dan posisi boleh dalam meter (`4.2`) atau persen ukuran
   arena (`42%`). Untuk menyalin layout dari handbook, meter lebih praktis.
2. Jalankan `./verify.sh`. Perintah ini menjalankan generator, `colcon build`, lalu semua cek.
   Kalau ukuran arena berubah, sebutkan ukuran yang diharapkan: `./verify.sh --arena-size 11x4.5`.
3. Jalankan `./render.sh` untuk memperbarui gambar di `docs/`.

`models/` dan `worlds/` adalah hasil generate, jadi jangan diedit langsung. Generator bisa juga
dijalankan sendiri: `python3 tools/generate_arena.py --config lain.yaml --out /folder/lain`.
Config boleh berisi `base: arena.yaml` dan hanya nilai yang berbeda, contohnya
[`config/test_5x12.yaml`](config/test_5x12.yaml).

## Nilai yang dipakai

### Dari rules

| Nilai | Dipakai | Rule |
|---|---|---|
| Ukuran arena | 10 × 4 m ("tidak lebih kecil dari", "sekitar" 4 × 10 m) | 8.4.1, 12.4.1 |
| Urutan zona | RAZ, OZ, sisi BCZ | 12.4.1 |
| Ukuran BCZ | 2 × 0,7 m | 12.10.2 |
| Penanda BCZ | tongkat belang merah-putih, tertanam tegak | 12.10.2 |
| Batu | maksimal 0,40 m (di arena: 0,13–0,40 m) | 8.4.3.1 |
| Kawah | lebar dan kedalaman maksimal 0,40 m (di arena: lebar 0,28–0,38 m, dalam 0,05–0,09 m) | 8.4.3.2 |
| Permukaan | regolith simulan, relatif datar, tanpa gundukan | 8.4.1, 8.4.3, 12.4.2 |
| AprilTag | ada di dinding arena | 12.4.3 |
| Start zone | di dalam RAZ (`start_raz`) atau sebelum OZ (`start_bcz`) | 12.4.1, 12.7.1 |
| Bentuk start zone | bujur sangkar ("starting square") | 12.6.1 |

### Asumsi

| Nilai | Dipakai | Dasar |
|---|---|---|
| Panjang RAZ / OZ / sisi BCZ | 3,33 / 3,34 / 3,33 m | Figure 8.1: RAZ 2,4 m dari 7,2 m |
| Ukuran start zone | 1,5 × 1,5 m | rover 1,13 × 1,01 m ditambah ruang gerak |
| Posisi start zone | 0,25 m dari dinding, sisi kanan | Figure 8.1 |
| Posisi dan arah BCZ | sisi kiri di ujung jauh, sisi 2 m searah panjang arena | Figure 8.1 |
| Tongkat | 6 buah (jarak maks. 1 m), Ø 3 cm, 0,5 m di atas dan 0,3 m di dalam regolith, belang 10 cm | – |
| Tinggi / tebal dinding | 0,8 m / 0,3 m, beton | taksiran dari foto Figure 8.1 |
| Jumlah dan posisi batu | 10, dalam dua gugusan dan beberapa batu kecil | Figure 8.1 |
| Jumlah dan posisi kawah | 3, semuanya di OZ | – |
| AprilTag | tag36h11, ID 0–9, 0,20 m, titik tengah 0,45 m di atas regolith, 2 di tiap ujung dan 3 di tiap sisi | papan 0,25 m muat di kertas A3 |
| Kekasaran terrain | RMS 4,5 mm | permukaan datar sempurna membuat rover berputar terlalu cepat; di sini 0,48 rad/s untuk perintah 0,5 |
| Tebal regolith, gesekan | 0,5 m; 0,8 | gesekan sama dengan `arch_arena` |
| Pencahayaan | satu lampu dominan sekitar 45°, bayangan lembut | – |
| Kamera depan: FOV, resolusi | 69° × 42°, 1280 × 720, 15 Hz | stream warna Intel RealSense D435 |
| Kamera depan: posisi | 0,25 m di depan pusat rover (muka depan bodi), tinggi 0,5 m, mendatar | diuji juga pada 0,6 m |

Kamera didefinisikan di `urdf/rover_with_camera.urdf.xacro`, yang meng-include rover dari
`rover_steering_v1` tanpa mengubahnya. Kalau kamera aslinya berbeda, ganti nilainya di sana.

Yang sengaja berbeda dari Figure 8.1, karena teks rules yang diikuti: ukuran arena (gambar:
3,6 × 7,2 m) dan ukuran BCZ (gambar: 1,5 × 1 m).

## Verifikasi

`./verify.sh` (sekitar 1 menit) keluar dengan kode 0 hanya kalau semuanya lolos:

1. `colcon build` dan `gz sdf -k` untuk tiap world.
2. Ukuran arena, BCZ, batu, dan kawah, diukur dari world dan mesh. Rintangan tidak menutupi
   start zone atau BCZ.
3. Jalur bebas batu, kawah, tongkat, dan dinding selebar minimal 1,4 m dari start zone ke RAZ
   dan ke BCZ.
4. Rover spawn stabil, keluar dari start zone, dan melintasi OZ tanpa menyentuh apa pun, dinilai
   dari `/odom` dan `/arena/contacts`. Di akhir, rover sengaja ditabrakkan ke dinding untuk
   membuktikan bahwa sentuhan memang terbaca.
5. Semua tag terbaca dari kamera simulasi 2 m di depannya, dan minimal satu tag terbaca oleh
   kamera rover dari pose start. Keduanya diuji pada tinggi 0,5 m dan 0,6 m.
6. Cek 2 dan 3 untuk arena 5 × 12 m.

Batas dari rules ditulis langsung di `tools/verify.py`, tidak dibaca dari config. Rute untuk cek 4
dicari otomatis dari geometri yang diukur, jadi tidak perlu diubah saat layout berganti.

## Batasan

- Regolith berupa permukaan kaku: tidak bisa digali, tidak berdebu, dan roda tidak ambles.
- Dari start zone, tag di dinding seberang berjarak hampir 9 m dan hanya sekitar 20 px di gambar.
  Dari 40 frame per konfigurasi, tag tepat di depan rover (ID 0, atau ID 5 dan 6 di `start_bcz`)
  selalu terbaca. Library AprilTag asli selalu membaca minimal 3 tag, termasuk ID 8 di dinding
  samping, sedangkan detektor OpenCV yang dipakai `verify.py` hanya 1–2. Kamera dengan resolusi
  lebih rendah atau FOV lebih lebar bisa gagal.

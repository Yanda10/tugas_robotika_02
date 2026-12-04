# lf_sim: Simulasi Robot Line Follower ROS 2 Humble dengan Sensor IR Kustom

Simulasi robot line follower di **ROS 2 Humble + Gazebo Classic 11**. Robot membaca garis hanya dengan **5 sensor IR (fotodioda)**. Sensornya dimodelkan sendiri sebagai **plugin Gazebo C++**, tanpa kamera. Kontrolernya **PID dalam C++** (`rclcpp`), dan ada tiga lintasan siap pakai.

Proyek tugas akhir mata kuliah Robotika, S1 Elektronika dan Instrumentasi, Universitas Gadjah Mada.

![Robot CAD dengan posisi 5 sensor IR](docs/robot_cad_preview.png)

## Fitur

- **Plugin sensor IR buatan sendiri** (`ir_array_plugin`). Tiap sensor membaca pantulan lantai dalam spot berbentuk kerucut (19 titik sampel), dilemahkan menurut kuadrat jarak, lalu dikonversi ke nilai ADC 10-bit (0 sampai 1023) dengan noise Gaussian. Hasilnya dipublikasikan pada 100 Hz.
- **Kontroler PID** dengan pembatas integral (anti-windup), perlambatan otomatis di tikungan, mode menyeberang celah garis, dan mode mencari garis yang hilang. Semua parameter bisa diubah saat simulasi berjalan.
- **Robot dari model CAD SolidWorks**: rangka, 2 motor dengan gear, papan sensor berbentuk chevron, dan LCD. Tersedia dalam tiga tingkat detail mesh.
- **Tiga lintasan**, termasuk lintasan dari gambar PNG buatan orang lain.
- **Lintasan didefinisikan sebagai teks** (`track.txt`). Gambar lantai di Gazebo dan peta yang dibaca sensor dibuat dari file yang sama, jadi keduanya dijamin cocok.

## Lintasan

| Lintasan | Argumen | Ukuran lantai | Isi |
| --- | --- | --- | --- |
| Besar | `track:=lf` (bawaan) | 8 × 8 m | angka 2, logo kapasitor, zig-zag, gelombang, panjang 19,6 m |
| Ringkas "RLC+" | `track:=compact` | 3 × 3 m | kapasitor, garis putus-putus, induktor, resistor, takikan "Z", loop dengan persilangan, panjang 9,65 m |
| Rangkaian (teman) | `track:=circuit` | 4,5 × 4,5 m | simbol resistor dan induktor, dari gambar PNG |

| Besar (`lf`) | Ringkas (`compact`) | Rangkaian (`circuit`) |
| --- | --- | --- |
| ![lf](docs/lintasan_preview.png) | ![compact](docs/compact_preview.png) | ![circuit](models/circuit_track/materials/textures/circuit_track.png) |

## Kebutuhan

- Ubuntu 22.04 dengan ROS 2 Humble (langsung atau di container Docker)
- Gazebo Classic 11 dan paket ROS berikut:

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-teleop-twist-keyboard \
  ros-humble-rqt-plot python3-colcon-common-extensions build-essential
```

Tidak ada library tambahan. Tekstur lantai (PNG) dibuat oleh program C++ di paket ini saat build.

## Instalasi dan build

```bash
mkdir -p ~/lf_ws/src && cd ~/lf_ws/src
git clone <url-repo-ini> lf_sim
cd ~/lf_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

Jalankan `source install/setup.bash` di setiap terminal baru, atau tambahkan ke `~/.bashrc`.

Kalau memakai Docker, izinkan jendela GUI dari host dulu: `xhost +local:docker`.

## Menjalankan

```bash
ros2 launch lf_sim sim.launch.py track:=compact
```

| Argumen | Pilihan | Bawaan | Fungsi |
| --- | --- | --- | --- |
| `track` | `lf`, `compact`, `circuit` | `lf` | memilih lintasan |
| `mesh` | `ringan`, `sedang`, `maks` | `sedang` | detail tampilan robot (57 rb, 127 rb, 247 rb segitiga) |
| `controller` | `true`, `false` | `true` | `false` = tanpa PID, robot digerakkan manual |

Perintah yang sering dipakai, dijalankan di terminal lain selama simulasi menyala:

```bash
# Kembalikan robot ke start tanpa menutup Gazebo
ros2 service call /reset_world std_srvs/srv/Empty

# Bekukan dan lanjutkan simulasi
ros2 service call /pause_physics std_srvs/srv/Empty
ros2 service call /unpause_physics std_srvs/srv/Empty

# Gerakkan robot manual (launch dengan controller:=false)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Lihat nilai sensor dan grafik error
ros2 topic echo /ir_sensors
ros2 run rqt_plot rqt_plot /lf/error/data
```

## Topic

| Topic | Tipe | Isi |
| --- | --- | --- |
| `/ir_sensors` | `std_msgs/Float32MultiArray` | 5 nilai ADC (0 sampai 1023), indeks 0 = sensor paling kiri, 100 Hz |
| `/cmd_vel` | `geometry_msgs/Twist` | perintah kecepatan dari PID ke roda |
| `/lf/error` | `std_msgs/Float32` | error posisi garis dalam meter (positif = garis di kiri) |
| `/odom` | `nav_msgs/Odometry` | odometri dari plugin differential drive |

## Tuning PID

Nilai bawaan untuk semua lintasan: **Kp = 90, Ki = 0, Kd = 3,0**. Kecepatan 0,20 m/s (`lf`: 0,25 m/s). Parameter bisa diubah saat robot berjalan. Tulis angka dengan desimal, karena ROS 2 menolak bilangan bulat untuk parameter bertipe double:

```bash
ros2 param set /line_follower kp 90.0
ros2 param set /line_follower kd 3.0
ros2 param set /line_follower base_speed 0.20
ros2 param dump /line_follower
```

Nilai dari `ros2 param set` hilang saat launch ditutup. Untuk menyimpannya, edit `config/<lintasan>_params.yaml` lalu `colcon build`.

| Parameter | Fungsi |
| --- | --- |
| `kp`, `ki`, `kd` | gain PID; ω = Kp·e + Ki·∫e dt + Kd·de/dt |
| `base_speed`, `min_speed` | kecepatan maju di lurusan dan kecepatan minimum di tikungan (m/s) |
| `max_turn` | batas kecepatan putar (rad/s) |
| `sensor_spacing` | jarak antar sensor (m), harus sama dengan `ir_pitch` di launch |
| `white_level`, `black_level` | kalibrasi ADC lantai putih dan garis hitam |
| `gap_center`, `gap_max`, `gap_speed` | menyeberang celah (kapasitor, garis putus-putus); `gap_max: 0` mematikannya |
| `lost_threshold`, `search_turn` | kapan garis dianggap hilang, dan kecepatan putar saat mencarinya |

## Cara kerja sensor IR

Gazebo tidak punya sensor IR pantulan, jadi `src/ir_array_plugin.cpp` memodelkannya:

1. Posisi tiap sensor di dunia dihitung dari pose robot ditambah offset sensor (didefinisikan di URDF).
2. Pantulan lantai di bawah sensor dibaca dari peta lintasan, dirata-rata dalam lingkaran spot IR. Jari-jari spot membesar sebanding tinggi sensor.
3. Intensitas dilemahkan sebanding (h₀/h)² bila sensor lebih tinggi dari tinggi nominal; di atas `max_height` hasilnya nol.
4. Nilai dikonversi ke ADC 10-bit, ditambah noise Gaussian, lalu dipublikasikan.

Warna abu-abu (misalnya tulisan di lintasan) memantulkan sebagian cahaya, sesuai tingkat keabuannya.

## Robot

| Ukuran (dari CAD) | Nilai |
| --- | --- |
| Diameter ban | 46,2 mm |
| Jarak antar roda | 15,34 cm |
| Sensor | 5 buah, jarak 3 cm; tiga tengah 13,0 cm dan dua luar 12,2 cm di depan poros roda (mengikuti papan chevron) |
| Tinggi sensor dari lantai | 6 mm |

Mesh berasal dari file STEP SolidWorks yang dikonversi ke COLLADA (`meshes/*.dae`). Collision memakai bentuk sederhana supaya fisika ringan. Ada bola caster tak terlihat di bawah papan sensor, karena model CAD tidak punya titik tumpu depan. Robot kotak versi awal masih tersedia sebagai pembanding di `urdf/lf_robot_basic.urdf.xacro`.

## Membuat lintasan sendiri

**Dari teks.** Buat folder model baru dengan isi seperti `models/compact_track/`, lalu tulis `track.txt`:

```text
floor 3.0 1024        # sisi lantai (m) dan resolusi tekstur (piksel)
width 0.03            # lebar garis (m)
start -0.24 -0.73 0   # posisi awal x y (m) dan arah (derajat)
S 0.4                 # lurus 0,4 m
L 0.3 90              # busur ke kiri, jari-jari 0,3 m, 90 derajat
R 0.05 120            # busur ke kanan
P 0.20                # pelat melintang sepanjang 0,20 m (tidak maju)
G 0.10                # celah 0,10 m tanpa garis
```

Setelah `colcon build`, log build mencetak `ujung lintasan: (x, y)`. Untuk lintasan tertutup, nilainya harus sama dengan titik `start`. Tambahkan pemanggilan `make_track_texture(<nama_model> <nama_png>)` di `CMakeLists.txt`, lalu tambahkan entri lintasan baru di dict `TRACKS` pada `launch/sim.launch.py` (world, posisi start, file parameter).

**Dari gambar.** Ubah gambar lintasan menjadi PGM grayscale persegi (garis hitam, lantai putih), simpan di folder model, lalu isi `track_pgm` dan `track_size` di `TRACKS`, seperti lintasan `circuit`. Ukuran `track_size` harus sama dengan `<size>` di `model.sdf`.

## Struktur paket

```text
lf_sim/
├── CMakeLists.txt, package.xml
├── include/lf_sim/track_map.hpp   # parser track.txt / PGM, dipakai bersama
├── src/
│   ├── ir_array_plugin.cpp        # plugin Gazebo: sensor IR
│   ├── line_follower_node.cpp     # node PID
│   └── track_texture_gen.cpp      # pembuat tekstur PNG (dijalankan saat build)
├── urdf/                          # robot CAD dan robot kotak lama
├── meshes/                        # mesh robot: ringan, sedang, maks
├── models/                        # lf_track, compact_track, circuit_track
├── worlds/                        # satu world per lintasan
├── launch/sim.launch.py
├── config/                        # parameter PID per lintasan
└── docs/                          # gambar untuk README
```

## Pemecahan masalah

| Gejala | Penanganan |
| --- | --- |
| `Package 'lf_sim' not found` | jalankan `source install/setup.bash` di workspace |
| `Failed to load plugin libir_array_plugin.so` | cek `install/lf_sim/lib/libir_array_plugin.so`, source ulang, launch lagi |
| Robot tidak terlihat atau ada galat mesh | pastikan launch lewat `ros2 launch lf_sim sim.launch.py` (launch menambahkan path mesh ke `GAZEBO_MODEL_PATH`) |
| Lantai abu-abu tanpa garis | tekstur belum ter-install; `colcon build` ulang |
| Robot berputar di tempat | sensor tidak melihat garis; cek `ros2 topic echo /ir_sensors` dan kalibrasi `white_level`/`black_level` |
| Robot meliuk di lurusan | naikkan `kd` atau turunkan `kp` |
| Robot keluar di tikungan tajam | naikkan `kp` atau turunkan `base_speed` |
| Gazebo lambat | pakai `mesh:=ringan`; cek render GPU dengan `glxinfo -B \| grep -i renderer` |
| Gazebo macet saat ditutup | satu `Ctrl+C`, lalu `pkill -9 gzserver` |

## Kredit dan lisensi

Kode di paket ini berlisensi MIT.

- Model CAD robot (`meshes/`): berasal dari rakitan SolidWorks `line-follower-robot` (Assem2.STEP). <!-- TODO: isi nama pembuat dan sumber/lisensinya -->
- Lintasan `circuit` (`models/circuit_track/`): dibuat oleh <!-- TODO: nama teman -->.

Lisensi MIT tidak otomatis berlaku untuk model CAD dan lintasan dari pihak lain; ikuti lisensi dari pembuatnya.

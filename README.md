# Line Follower TA Robotika (ROS 2 Humble + Gazebo Classic)

Robot line follower di simulasi Gazebo: 14 sensor IR reflektif virtual, pengendali PID, penanganan percabangan,
area hitam, dan garis putus-putus. Ada dua arena yang bisa dipilih saat launch, masing-masing dengan pengaturan PID sendiri.

```
config/   line_follower.yaml   parameter bersama semua arena (sensor, ingatan garis, area hitam, dst.)
          arenas.yaml          daftar arena: ukuran map, pose spawn, sumber PDF
          pid/<arena>.yaml     PID + kecepatan + percabangan per arena (menimpa line_follower.yaml)
data/     bags/                tempat rosbag (isinya tidak ikut git)
docker/   Dockerfile.base      base image bersama (ROS 2, Gazebo, Nav2, TurtleBot3, ...)
          Dockerfile           image project ini (turunan base) + compose.yaml + entrypoint.sh
launch/   sim.launch.py        Gazebo + robot + sensor + PID
maps/     arena_test.pdf, worlds/<arena>.world, models/<arena>/ (track.png, track.dae, track_black.stl),
          build_arena.py, make_line_mesh.py
src/lf_robot/  ir_sensor_node (IR reflektif), line_follower_node (PID), pid.py, line_sensing.py, urdf/, meshes/
tests/    ray_check.py, lost_check.py, check_config.py (uji offline), _arena.py, _floor.py (pembantu)
```

## 1. Mulai cepat
Prasyarat di komputer (host): Docker + plugin Compose, dan layar X11 untuk GUI Gazebo (Linux).
```bash
# 1) sekali: build base image (dari folder repo ini)
docker build -f docker/Dockerfile.base -t robotics-base:humble \
  --build-arg UID=$(id -u) --build-arg GID=$(id -g) docker/
# 2) build image project lalu masuk container (dari folder docker/)
xhost +local:docker
cd docker && docker compose build && docker compose run --rm lf
# 3) di dalam container: build workspace, lalu jalankan
cd /ws && colcon build --symlink-install && source install/setup.bash
ros2 launch /ws/launch/sim.launch.py arena:=arena_test
```

## 2. Docker
Ada dua image. **Base** (`docker/Dockerfile.base`, tag `robotics-base:humble`) berisi dependensi yang selalu sama untuk semua
project robotika, jadi project lain cukup `FROM robotics-base:humble`. **Project** (`docker/Dockerfile`, tag `lf-robot:humble`)
menambahkan hanya yang khusus project ini.

### 2.1 Dependensi yang SUDAH ada di Dockerfile.base
Base: `ros:humble-ros-base-jammy` (Ubuntu 22.04). Tidak perlu dipasang ulang di project ini.

| Kelompok | Isi | Dipakai project ini? |
|---|---|---|
| ROS 2 Humble (ros-base) | rclpy, launch, ament, std_msgs, sensor_msgs, geometry_msgs, tf2, ... | ya (node, launch) |
| Build | `python3-colcon-common-extensions`, `python3-pip`, `python3-rosdep` | colcon dan pip ya |
| Alat dasar | `git`, `nano`, `tree`, `iputils-ping`, `net-tools` | pelengkap |
| Gazebo Classic | `gazebo` (gazebo11), `ros-humble-gazebo-ros-pkgs` | ya: `gazebo.launch.py`, `spawn_entity.py`, plugin diff drive dan ray sensor |
| Visualisasi dan debug | `ros-humble-rviz2`, `ros-humble-rqt-graph`, `ros-humble-tf2-tools` | opsional (lihat grafik node/TF) |
| Demo ROS 2 | `ros-humble-demo-nodes-cpp`, `ros-humble-demo-nodes-py` | tidak |
| Navigasi dan SLAM | `ros-humble-navigation2`, `ros-humble-nav2-bringup`, `ros-humble-nav2-map-server`, `ros-humble-slam-toolbox` | tidak (untuk modul lain) |
| TurtleBot3 | `ros-humble-turtlebot3`, `-msgs`, `-simulations`, `-cartographer`, `-teleop` | tidak (untuk modul lain) |

Base juga menyiapkan: user non-root `dev` (UID/GID mengikuti host lewat `--build-arg`), `~/.bashrc` yang otomatis
`source` ROS, Gazebo (`/usr/share/gazebo/setup.bash`), dan `/ws/install/setup.bash` bila sudah di-build, variabel
`TURTLEBOT3_MODEL=waffle_pi` dan `GAZEBO_MODEL_PATH` TurtleBot3 (tidak dipakai project ini), serta folder `/ws/{build,install,log,src}`
milik `dev` supaya volume yang di-mount kosong tidak memicu *Permission denied*.

### 2.2 Yang ditambahkan Dockerfile project (tidak ada di base)
| Paket | Untuk apa |
|---|---|
| `ros-humble-xacro`, `ros-humble-robot-state-publisher` | `sim.launch.py` memproses URDF (xacro) dan menerbitkannya |
| `python3-numpy` | `ir_sensor_node`, `pid.py`, tes offline |
| `python3-pil`, `poppler-utils` | `maps/build_arena.py` (PDF ke png lewat `pdftoppm`) dan tes offline |
| pip: `trimesh`, `rtree`, `opencv-python-headless`, `mapbox-earcut` (+ `numpy<2`) | membangun mesh arena (`build_arena.py`) dan `tests/ray_check.py` |

`numpy` dikunci `<2` supaya tidak menimpa numpy bawaan apt yang dipakai paket ROS Humble. Paket pip hanya untuk alat offline,
bukan untuk menjalankan robot.

### 2.3 Build dan masuk container
Jalankan `docker build` dari folder repo, dan `docker compose` dari folder `docker/`:
```bash
docker build -f docker/Dockerfile.base -t robotics-base:humble \
  --build-arg UID=$(id -u) --build-arg GID=$(id -g) docker/     # sekali, atau saat Dockerfile.base berubah
xhost +local:docker                                              # izinkan GUI (Linux/X11), tiap login desktop
cd docker
docker compose build                                             # build lf-robot:humble
docker compose run --rm lf                                       # shell sekali pakai, container dihapus saat keluar
# atau container tetap hidup:
docker compose up -d && docker exec -it lf_robot bash            # terminal tambahan: ulangi perintah exec
```
`compose.yaml` me-mount seluruh repo ke `/ws` (edit di host langsung terlihat di container), memakai `network_mode: host`,
meneruskan `DISPLAY` dan `/tmp/.X11-unix` untuk GUI, dan menyimpan `build/`, `install/`, `log/` di named volume
(`lf_build`, `lf_install`, `lf_log`) supaya hasil build tidak hilang dan tidak bercampur dengan file di host.

Di dalam container, build workspace sekali (ulangi bila mengubah `setup.py`, `package.xml`, atau menambah file di
`src/lf_robot/`; dengan `--symlink-install`, perubahan isi `.py` dan `.xacro` langsung terpakai):
```bash
cd /ws && colcon build --symlink-install && source install/setup.bash
```

### 2.4 Masalah umum Docker
| Gejala | Penyebab | Solusi |
|---|---|---|
| `pull access denied` / `robotics-base:humble not found` saat `compose build` | base image belum dibuat | jalankan `docker build -f docker/Dockerfile.base ...` (bagian 2.3) |
| Gazebo/RViz: `cannot connect to display` | `xhost` belum dijalankan atau `DISPLAY` kosong | `xhost +local:docker` di host; cek `echo $DISPLAY` |
| `Permission denied` di `/ws/build`, `/ws/install` | UID/GID base image tidak sama dengan user host | build ulang base dengan `--build-arg UID=$(id -u) --build-arg GID=$(id -g)` |
| `Package 'lf_robot' not found` | workspace belum di-build di container ini | `cd /ws && colcon build --symlink-install && source install/setup.bash` |
| Gazebo menggantung saat start | gzserver mencari model lewat internet | sudah dicegah launch (`GAZEBO_MODEL_DATABASE_URI` dikosongkan); tunggu beberapa detik, atau `verbose:=true` |
| Simulasi lambat tanpa GPU | rendering perangkat lunak | `gui:=false` (hanya gzserver); sensor IR memakai ray sensor, tanpa render kamera |

## 3. Cara pakai
Semua perintah di bawah dijalankan di dalam container (setelah `colcon build` dan `source install/setup.bash`).
```bash
ros2 launch /ws/launch/sim.launch.py                                  # arena_inspire (bawaan)
ros2 launch /ws/launch/sim.launch.py arena:=arena_test                # arena uji
ros2 launch /ws/launch/sim.launch.py arena:=arena_test kp:=0.8 base_speed:=0.1   # timpa sebagian PID
ros2 launch /ws/launch/sim.launch.py follow:=false                    # hanya spawn robot (cek posisi/sensor)
ros2 launch /ws/launch/sim.launch.py gui:=false                       # tanpa jendela Gazebo
```
Launch mencetak arena, world, pose spawn, dan file PID yang dipakai. Cek cepat:
`ros2 topic echo /line_sensor/state` (bit sensor) dan `ros2 topic echo /cmd_vel` (perintah gerak).

| Argumen | Bawaan | Arti |
|---|---|---|
| `arena` | `arena_inspire` | `arena_inspire` atau `arena_test`: memilih world, map, pose spawn, dan file PID |
| `pid_file` | kosong | file PID lain (path penuh); kosong = `config/pid/<arena>.yaml` |
| `kp`, `ki`, `kd`, `base_speed` | kosong | menimpa nilai dari file PID untuk sekali jalan |
| `junction_policy`, `junction_sequence` | kosong | menimpa kebijakan percabangan (`straight`/`left`/`right`, mis. `"L,S,R"`) |
| `x`, `y`, `yaw` | kosong | menimpa pose spawn dari `arenas.yaml` (m, m, rad) |
| `follow` | `true` | `false` = robot hanya spawn, PID tidak jalan |
| `ir_node` | `true` | `false` = `ir_sensor_node` tidak dijalankan (isolasi masalah) |
| `ir_rate` | kosong (100) | Hz tiap sensor IR |
| `gui`, `verbose` | `true`, `false` | jendela Gazebo, log Gazebo rinci |
| `spawn_delay` | `6.0` | detik menunggu gzserver sebelum robot di-spawn |
| `world` | kosong | path world; kosong = `maps/worlds/<arena>.world`, `empty` = world kosong |

## 4. Arena
Didaftar di `config/arenas.yaml`:

| arena | map | keterangan |
|---|---|---|
| `arena_inspire` (bawaan) | 3.3 x 4.4 m | arena sebelumnya (INSPIRE 2026) |
| `arena_test` | 2.0 x 1.53 m | arena uji dari `maps/arena_test.pdf`: jalur tunggal dengan garis putus-putus, zigzag, oktagon, dan 2 persilangan |

Tiap arena = `maps/models/<arena>/` (`meshes/track.png` gambar, `track.dae` bidang bertekstur seukuran map, `track_black.stl`
area hitam sebagai collision untuk sensor IR) + `maps/worlds/<arena>.world` + `config/pid/<arena>.yaml`.
Gambar: atas = +Y, kanan = +X, pusat map = (0, 0).

## 5. PID per arena
Pengaturan PID, kecepatan, dan percabangan tiap arena disimpan di **`config/pid/<arena>.yaml`**, jadi pindah arena tidak perlu
mengubah parameter lagi. Launch memuat tiga lapis, yang belakangan menang:

1. `config/line_follower.yaml` : parameter bersama semua arena
2. `config/pid/<arena>.yaml` : nilai khusus arena yang dipilih
3. argumen launch (`kp:=`, `ki:=`, `kd:=`, `base_speed:=`, `junction_policy:=`, `junction_sequence:=`)

Isi awal tiap file PID (nilainya sama untuk kedua arena; ganti sendiri sesuai hasil tuning):

| Parameter | Nilai | Arti |
|---|---|---|
| `kp`, `ki`, `kd` | 0.25, 0.2, 0.025 | gain PID (satuan error = jarak antar sensor, rentang +-5.5) |
| `setpoint` | 0.0 | 0.0 = garis tepat di tengah array |
| `integral_limit` | 100.0 | batas integral (lihat catatan di bawah) |
| `base_speed` | 0.25 | m/s |
| `turn_slowdown` | 0.35 | kecepatan dikurangi sampai (1-x) saat error maksimum |
| `max_angular` | 3.14 | rad/s |
| `junction_policy`, `junction_sequence` | `straight`, `" "` | keputusan di percabangan: bawaan, atau urutan `"L,S,R"` |

Parameter `line_follower_node` lain boleh ditambahkan ke file arena (mis. `lost_speed`, `edge_weight`); nilainya menimpa
`line_follower.yaml` hanya untuk arena itu. Nama parameter yang salah ketik akan ditandai `check_config.py`.

Catatan `integral_limit: 100.0`: node hanya menerima 0..50. Di luar rentang, node memakai default 5.0 dan mencatat error saat
start, sehingga nilai 100 tidak berlaku. Turunkan ke 50 atau kurang, atau naikkan batas `integral_limit` di `RANGES` pada
`line_follower_node.py`. `python3 tests/check_config.py` menandai ini.

Mengubah PID saat jalan (tanpa launch ulang) dan memuat file arena:
```bash
ros2 param set /line_follower_node kp 0.8
ros2 param set /line_follower_node enabled false          # berhenti
ros2 param load /line_follower_node /ws/config/pid/arena_test.yaml
```
Satu percobaan dengan file lain: `ros2 launch /ws/launch/sim.launch.py arena:=arena_test pid_file:=/ws/config/pid/coba.yaml`.
Selalu jalankan `python3 tests/check_config.py` setelah mengedit yaml: tipe atau rentang yang salah membuat node memakai default.

## 6. Sensor IR reflektif (`ir_sensor_node`)
`/line_sensor/state` (`std_msgs/Int32`): bit ke-i = 1 jika sensor ke-i di atas garis hitam, sensor 0 (LSB) = paling kiri.
14 sensor, garis di tengah ~ bit 6 dan 7 = 192. Satu-satunya cara baca sensor adalah IR reflektif (tidak ada mode kamera atau gambar):
- Tiap sensor = **ray sensor** Gazebo (5 sinar melintang menghadap lantai) di `/ir_sensors/ir_<i>/scan`.
- Nilai tiap sinar = **`laser_retro`** permukaan yang ditabrak (kolom `intensities` LaserScan): lantai putih = 255
  (`maps/worlds/<arena>.world`), area hitam = 25 (collision mesh `maps/models/<arena>/meshes/track_black.stl`).
  Area putih di dalam area hitam (garis putih) menjadi lubang pada mesh, jadi terbaca putih.
- `ir_sensor_node` merata-ratakan sinar jadi satu bit: gelap rata-rata >= `on_ratio`. `ir_white` dan `ir_black` di yaml harus
  sama dengan nilai retro di world/model; `ir_noise` menambah derau pada intensitas (0 = tanpa derau).
- Tanpa render, jadi laju stabil di Docker tanpa GPU.
```bash
ros2 topic echo --once /ir_sensors/ir_6/scan --field intensities   # putih ~255, hitam ~25
ros2 topic hz /line_sensor/state
```

## 7. Uji offline (tanpa Gazebo)
```bash
python3 tests/check_config.py                                   # validasi line_follower.yaml + config/pid/*.yaml
python3 -I tests/ray_check.py --arena arena_test --loop --time 170 --out /tmp/loop.png
python3 -I tests/lost_check.py --arena arena_test --time 60     # arah putar saat garis hilang
```
- `check_config.py`: sintaks, tipe, rentang, nama parameter salah ketik, dan tiap arena punya file PID.
- `ray_check.py`: membandingkan bit dari sinar IR dengan bit dari `track.png`; dengan `--loop` menjalankan robot + PID memakai
  parameter gabungan (`line_follower.yaml` + `config/pid/<arena>.yaml`) dan menggambar lintasannya (`--out`).
  `--image-loop` memakai bit dari gambar sebagai pembanding.
- `lost_check.py`: menguji arah putar saat garis hilang. Posisi sensor dan skala dibaca dari URDF.

Semua tes menerima `--arena`.

## 8. Menambah atau mengubah arena
1. Taruh PDF di `maps/` (rasio halaman = rasio map). Tambahkan arena di `config/arenas.yaml` (`width`, `height`, `pdf`, `spawn`).
2. Bangun berkas map (butuh `pdftoppm` dan paket pip; sudah ada di image project):
   ```bash
   python3 maps/build_arena.py <arena>     # PDF -> track.png -> track.dae -> track_black.stl
   ```
   Arena tanpa `pdf` di `arenas.yaml` memakai `track.png` yang sudah ada di `maps/models/<arena>/meshes/` (hanya dae + stl dibangun ulang).
   `--no-png` mencegah PDF dirender ulang; `--px` mengatur lebar png (bawaan 4096).
3. Salin `maps/worlds/arena_test.world` menjadi `maps/worlds/<arena>.world`, lalu ganti baris `<include><uri>model://...`.
   Salin juga `maps/models/arena_test/model.sdf` dan `model.config` ke `maps/models/<arena>/`, ganti nama modelnya.
4. Salin `config/pid/arena_test.yaml` menjadi `config/pid/<arena>.yaml`, lalu sesuaikan.
5. Uji: `python3 tests/check_config.py` dan `python3 -I tests/ray_check.py --arena <arena> --loop --time 170 --out /tmp/loop.png`.

`build_arena.py` memberi peringatan bila rasio gambar tidak sama dengan `width/height`. Garis `arena_test` di ukuran asli PDF
sekitar 15 mm (lebar array sensor sekitar 7 cm).

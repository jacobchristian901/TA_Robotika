# Line Follower TA Robotika (ROS 2 Humble + Gazebo Classic)

```
config/   line_follower.yaml (parameter sensor & PID), arenas.yaml (daftar arena: ukuran, spawn)
data/     bags/ raw/
docker/   Dockerfile, compose.yaml, entrypoint.sh
docs/
launch/   sim.launch.py
maps/     arena_test.pdf, worlds/<arena>.world, models/<arena> (track.png/.dae + track_black.stl), build_arena.py, make_line_mesh.py
src/lf_robot/  node ir_sensor & PID, urdf/, meshes/
tests/    sim_check.py, lost_check.py, ray_check.py, check_config.py (uji offline; semua menerima --arena)
```

## 1. Docker
```bash
# (sekali) build base image bersama
docker build -f Dockerfile.base -t robotics-base:humble --build-arg UID=$(id -u) --build-arg GID=$(id -g) .
# build & masuk container project ini
xhost +local:docker            # izinkan GUI (Linux/X11)
cd docker && docker compose build
docker compose run --rm lf     # atau: docker compose up -d && docker exec -it lf_robot bash
# (jalankan dari folder docker/)
```
Di dalam container:
```bash
cd /ws && colcon build --symlink-install && source install/setup.bash
```

## 2. Pilih arena
Ada dua arena, didaftar di `config/arenas.yaml`:

| arena | map | keterangan |
|---|---|---|
| `arena_inspire` (bawaan) | 3.3 x 4.4 m | arena sebelumnya (INSPIRE 2026) |
| `arena_test` | 2.0 x 1.53 m | arena uji dari `maps/arena_test.pdf` (jalur tunggal: garis putus-putus, zigzag, oktagon, 2 persilangan) |

Pilih saat launch dengan `arena:=`. Argumen ini sekaligus memilih world (`maps/worlds/<arena>.world`), model map
(`maps/models/<arena>/`), ukuran map untuk `ir_sensor_node`, pose spawn, dan kebijakan percabangan arena itu
(`arena_test` memakai `junction_policy: straight` karena jalurnya melewati persilangan lurus).
Pose spawn bisa ditimpa: `x:= y:= yaw:=`; kebijakan percabangan: `junction_policy:=` / `junction_sequence:=`.

Tiap arena = `meshes/track.png` (gambar), `track.dae` (bidang bertekstur, ukuran width x height), `track_black.stl`
(area hitam sebagai collision untuk sensor IR). Menambah/mengubah arena atau PDF-nya:
```bash
# edit config/arenas.yaml (width, height, pdf, spawn), taruh PDF di maps/, lalu:
pip install opencv-python-headless mapbox-earcut pyyaml     # sekali
python3 maps/build_arena.py arena_test       # PDF -> track.png -> track.dae -> track_black.stl  (butuh pdftoppm)
python3 maps/build_arena.py arena_inspire    # arena tanpa pdf: png sudah ada, hanya dae + stl
```
Rasio gambar harus sama dengan width/height di `arenas.yaml` (skrip memberi peringatan bila tidak). Garis `arena_test`
di ukuran asli PDF ~15 mm (lebar array sensor ~7 cm). Arena baru juga butuh `maps/worlds/<arena>.world` (salin dari
`arena_test.world`, ganti baris `<include><uri>model://...`).

## 3. Jalankan
```bash
ros2 launch /ws/launch/sim.launch.py                         # arena_inspire: simulasi + sensor + PID
ros2 launch /ws/launch/sim.launch.py arena:=arena_test       # arena uji
ros2 launch /ws/launch/sim.launch.py follow:=false           # hanya spawn robot (cek posisi/sensor)
ros2 launch /ws/launch/sim.launch.py arena:=arena_test kp:=0.8 base_speed:=0.1
```
Launch mencetak arena, world, pose spawn, dan override yang dipakai. Cek: `ros2 topic echo /line_sensor/state`.

## 4. Sensor IR reflektif (`ir_sensor_node`)
`/line_sensor/state` (`std_msgs/Int32`): bit ke-i = 1 jika sensor ke-i di atas garis hitam, sensor 0 (LSB) = paling kiri.
14 sensor, garis di tengah ~ bit 6 dan 7 = 192.

Mode bawaan `ray` = IR sungguhan secara fisika:
- Tiap sensor = **ray sensor** Gazebo (5 sinar melintang menghadap lantai, setinggi 4 mm x skala) di `/ir_sensors/ir_<i>/scan`.
- Nilai tiap sinar = **`laser_retro`** permukaan yang ditabrak (kolom `intensities` pada LaserScan): lantai putih = 255
  (`maps/worlds/<arena>.world`), area hitam map = 25 (collision mesh `maps/models/<arena>/meshes/track_black.stl`).
  Area putih di dalam area hitam (garis putih) menjadi lubang pada mesh, jadi terbaca putih.
- `ir_sensor_node` merata-ratakan sinar jadi satu bit: gelap rata-rata >= `on_ratio`. `ir_white`, `ir_black` di yaml harus sama
  dgn nilai retro di world/model; `ir_noise` menambah derau pada intensitas (0 = tanpa derau).
- Tanpa render, jadi laju stabil di Docker tanpa GPU. Badan robot diberi retro putih supaya tidak pernah terbaca garis.

```bash
ros2 launch /ws/launch/sim.launch.py                       # ir_mode:=ray (bawaan)
ros2 launch /ws/launch/sim.launch.py ir_mode:=texture      # cadangan: baca gambar lantai langsung
ros2 topic echo --once /ir_sensors/ir_6/scan --field intensities   # putih ~255, hitam ~25
ros2 topic hz /line_sensor/state
```
Map berubah (PDF/gambar baru)? Bangun ulang dengan `python3 maps/build_arena.py <arena>` (lihat bagian 2).
Uji offline sinar vs gambar: `pip install trimesh rtree` lalu `python3 -I tests/ray_check.py --arena arena_test --loop`.

## 5. PID (`line_follower_node`)
Error = posisi garis (satuan indeks sensor, -6.5..+6.5, rata-rata sensor aktif) - `setpoint` (0 = tengah array).
`angular.z = -(kp*e + ki*∫e + kd*de/dt)`. Default kp=0.5, ki=0, kd=0. Ubah saat jalan:
```bash
ros2 param set /line_follower_node kp 0.8
ros2 param set /line_follower_node base_speed 0.12
ros2 param set /line_follower_node enabled false   # berhenti
```
Daftar parameter: `config/line_follower.yaml`.

## 6. Uji offline tanpa Gazebo
`python3 -I tests/sim_check.py --arena arena_test --kp 0.5 --speed 0.1` memakai kode sensor + PID yang sama di atas texture map.
`python3 -I tests/ray_check.py --arena arena_test --loop --time 170 --out /tmp/loop.png` menjalankan robot + PID dengan parameter
`config/line_follower.yaml` memakai bit dari sinar IR (tambah `--image-loop` untuk bit dari gambar) dan menggambar lintasannya.

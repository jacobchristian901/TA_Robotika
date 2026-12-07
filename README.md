# Line Follower TA Robotika (ROS 2 Humble + Gazebo Classic)

```
config/   line_follower.yaml (parameter sensor & PID)
data/     bags/ raw/
docker/   Dockerfile, compose.yaml, entrypoint.sh
docs/
launch/   sim.launch.py
maps/     track.pdf, line_follower.world, models/track (texture), pdf_to_texture.sh
src/lf_robot/  node ir_sensor & PID, urdf/, meshes/
tests/    sim_check.py (uji offline)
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

## 2. Map dari PDF
`maps/track.pdf` -> PNG 4096 px (sudah dibuat di `maps/models/track/materials/textures/track.png`).
Ulangi bila PDF berubah: `/ws/maps/pdf_to_texture.sh`.
Map = bidang datar bertekstur (`maps/models/track/model.sdf`), ukuran **6.6 x 3.4 m** (PDF 66x34 cm diskala 10x
supaya garis jadi ~2 cm, cocok dengan robot lebar ~18 cm). Ubah 2 angka `size` di model.sdf untuk skala lain
(spawn pose ikut diubah).

## 3. Jalankan
```bash
ros2 launch /ws/launch/sim.launch.py                 # simulasi + sensor + PID
ros2 launch /ws/launch/sim.launch.py follow:=false   # hanya spawn robot (cek posisi/kamera)
ros2 launch /ws/launch/sim.launch.py kp:=0.8 base_speed:=0.1
```
Cek: `ros2 topic echo /line_sensor/state`, `ros2 run rqt_image_view rqt_image_view` (topik `/line_camera/image_raw`).

## 4. Sensor (`ir_sensor_node`)
`/line_sensor/state` (`std_msgs/Int32`): bit ke-i = 1 jika sensor ke-i di atas garis hitam, sensor 0 (LSB) = paling kiri.
14 sensor, garis di tengah ~ `0b00000110000000` = 384. Sekarang sensor dihitung dari kamera top-down; link `ir_0..ir_13`
di URDF sudah ada untuk menempelkan plugin IR nanti. Topik tetap sama, PID tidak berubah.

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
`python3 -I tests/sim_check.py --kp 0.5 --speed 0.1` memakai kode sensor + PID yang sama di atas texture map.

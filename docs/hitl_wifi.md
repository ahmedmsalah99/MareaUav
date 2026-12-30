# Pi-in-the-loop over Wi-Fi (mocap sim)

The PC runs Gazebo, PX4 SITL **and the Micro XRCE-DDS agent**. The Raspberry Pi runs our
nodes. Both are on the same Wi-Fi. Leave the Pixracer disconnected.

| PC | Pi |
|---|---|
| Gazebo: drone, pad, camera, sonar, fake mocap | `ros2_sim_mocap.launch.py` (all our nodes) |
| PX4 SITL, QGroundControl | |
| `MicroXRCEAgent` | |

The agent goes on the PC because across Wi-Fi only some `/splash/fmu/out` topics appeared
and arming failed. For a cabled setup see [hitl.md](hitl.md).

**Limits.** Wi-Fi delivers in bursts (gaps of seconds were measured), so this tests the
logic and the Pi's load, not flight timing. Gazebo stamps camera frames in sim time while
our nodes use clock time, so guidance uses the drone's current position instead of its
position when the frame was taken. Do not judge landing accuracy or pad height from it.

## 1. Once
Both machines: same Wi-Fi, and `ROS_DOMAIN_ID` left unset (or equal on both). Allow the
traffic through any firewall on the PC.

**Same clock** (`<pc-ip>` is the PC's address as the Pi reaches it):
```bash
sudo apt install -y chrony                 # both
```
PC, add to `/etc/chrony/chrony.conf` (`<pi-subnet>`: the Wi-Fi subnet, or `100.64.0.0/10`
if `<pc-ip>` is a Tailscale address):
```
allow <pi-subnet>
local stratum 10
```
Pi, add to `/etc/chrony/chrony.conf`:
```
server <pc-ip> iburst prefer
```
`sudo systemctl restart chrony` on both, then `chronyc tracking` on the Pi: the offset
should be a few milliseconds or less. **Remove the Pi's `server` line before flying.**

**Pi:** `sudo apt install -y ros-humble-topic-tools` (the sim sonar relay).

**PX4 SITL** (`pxh>` console): the agent is local, so the agent address must be the default.
If it was ever changed: `param reset UXRCE_DDS_AG_IP`. Load `mocap_ekf2_qgc.params` in
QGroundControl, as for mocap sim.

**Camera rate.** In
`PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris/iris.sdf.jinja`,
set the **camera** (`<sensor name='image' type='camera'>`) to
`<update_rate>10</update_rate>` (from 30). Leave the sonar's `update_rate` at 30.

## 2. Build for the Pi
`install_sim`, separate from the flight build. On the PC:
```bash
cd vision_dashing_ws
M2M_MODE=3 ./pi_docker/build.sh
rsync -av --delete pi_out/install_sim/ pi@<pi-ip>:/home/pi/MareaUav/vision_dashing_ws/install_sim/
```

## 3. Run, in this order
1. **PC:** `source vision_dashing_ws/mocap_sim_env.sh && MicroXRCEAgent udp4 -p 8888`
2. **PC:** `source vision_dashing_ws/mocap_sim_env.sh`, then in `PX4-Autopilot`:
   `make px4_sitl gazebo-classic_iris__iris_mocap`
3. **PC, `pxh>` console, every time or once (it is saved):**
   `param set COM_OF_LOSS_T 5`
4. **Pi:** `source ~/MareaUav/vision_dashing_ws/pi_hitl_env.sh && ros2 launch load_nodes ros2_sim_mocap.launch.py record:=false`
5. **PC:** `source vision_dashing_ws/mocap_sim_env.sh && python3 vision_dashing_ws/src/px4_bridge/scripts/offboard_arm.py`

Do **not** also launch our nodes, or an agent, on the Pi or the PC beyond the above.

> `COM_OF_LOSS_T 5` lets PX4 wait 5 s without an offboard heartbeat before its failsafe
> (default 1 s). **Simulator only, never on the real Pixracer.** Undo:
> `param reset COM_OF_LOSS_T`.

## 4. If it does not arm, or failsafes
On the PC, about 30 s each; look at `max`, the longest gap:
```bash
ros2 topic hz /splash/fmu/in/offboard_control_mode
ros2 topic hz /splash/fmu/in/vehicle_visual_odometry
```
Gaps of a second or more mean the Wi-Fi is not delivering: PX4 then reports "offboard
signal lost" or "local position invalid". Arming can take several attempts. The PX4
console prints the reason of a failsafe (`Failsafe activated: ...`).

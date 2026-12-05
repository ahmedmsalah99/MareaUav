# VisionSystem with Gazebo simulator and PX4 SITL simulation

## Objective:
Research of a shipwrecked person, releasing payload and Landing on a platform using vision system and ultrasonic sensor

## Download phase:

### In the repo folder:

Firstly, load its sub-modules

Then:

	1. Firmware module: branch v1.16.1, download it from the official PX4 github.
	inject this command: git clone --recursive https://github.com/PX4/Firmware.git -b v1.16.1
	Move to Tools and substitute sitl_gazebo models and world files with the one contained in this git folder.
		
	2. vision_humble_ws: the workspace with all required nodes.

	3. fsm_raspicam module: branch master.
	This module is needed when using the raspicamera in real tests; it should be put inside
	vision_humble_ws in real tests, while kept outside in simulations.
	
	4. RaspiCam module: branch master.
	Needed to handle the camera images as a suupport for fsm_raspicam. To be compiled apart. Read the instructions.

## Initial setup:

In a new folder run
```
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
mkdir build && cd build
cmake ..
make
sudo make install
```

Then try to run

```
MicroXRCEAgent udp4 -p 8888
```

This is important to dynamically bridge uORB messages from PX4 to ROS2.


### Compile the workspace:
```
cd vision_humble_ws
source environment.sh
colcon build
```

### Link Gazebo plugins:
 After compiling the workspace, check the "vision_humble_ws/build/payload/libpayloadPlugin.so" and "vision_humble_ws/build/landingplat/libplatformPlugin.so"

 Copy the two files into your GAZEBO_PLUGIN_PATH.
 To check your current plugin path:
 ```
 echo $GAZEBO_PLUGIN_PATH
 ```
To set a new one use
```
export GAZEBO_PLUGIN_PATH=$GAZEBO_PLUGIN_PATH:your_path
```

### To set the simulation with the vision system:
If you are running a real test, run instead setup_variable_real.sh.

It links Gazebo with Firmware, the bridge with Guidance controller, it includes the plugin for the platform.


For simulation  

1. run:

```
cd vision_humble_ws
source environment.sh
ros2 launch load_nodes ros2_sim.launch.py
```

2. In another terminal run:
```
MicroXRCEAgent udp4 -p 8888
```
3. To run the simulation:

```
cd vision_humble_ws
source install/setub.bash
```
then cd to your PX4 cloned repo and run:
```
make px4_sitl gazebo-classic_iris__iris
```

4. In the last terminal write:
```
commander arm
commander mode offboard
```
or do it in QGroundControl. You can also takeoff then change the mode to offboard in QGroundControl (recommended).
 

5. ros2bag:
```
source install/setub.bash
ros2 bag play ../tarmem/folder
```
this node allows to replay catamaran's behavior on landing platform

## HITL TEST:

1. Firmware module (Firmware directory):
```
DONT_RUN=1 make px4_sitl_rtps gazebo
source Tools/setup_gazebo.bash $(pwd) $(pwd)/build/px4_sitl_rtps
```

plug in the Pixhawk, go to vision_melodic_ws and issue:

NEEDS M2M_INCLUDE => source environment.sh and setup_variable.sh first

```
. devel/setup.bash
roslaunch load_nodes load_simulation.launch
```

The other terminals don't change wrt SITL

## REAL TEST:

2. roscore (ros_melodic_ws):
```
. install_isolated/setup.bash
roscore
```

3. ros1_bridge (vision_dashing_ws directory):
```
. ../ros_melodic_ws/install_isolated/setup.bash
. ../ros2_dashing_ws/install/setup.bash
export ROS_MASTER_URI=http://localhost:11311
ros2 run ros1_bridge dynamic_bridge --bridge-all-2to1-topics
```

4. Mavros (vision_melodic_ws):

NEEDS M2M_INCLUDE => source environment.sh and setup_variable_real.sh first

```
. devel/setup.bash
roslaunch load_nodes load_mavros.launch
```

5. RTPS Agent (vision_dashing_ws):

```
. install/setup.bash
micrortps_agent -d /dev/ttyUSB0
```

6. RTPS Client (on Firmware NuttShell)

Disable Mavlink instance 0 in QGC parameters (we don't want RTPS and Mavlink to run in the same channel)

```
micrortps_client start -d /dev/ttyS1 -b 460800
```

7. apriltag + lcm_bridge + ultrasonic_sensor + payload_releaser + fsm_raspicam modules:

NEEDS M2M_INCLUDE => source environment.sh and setup_variable_real.sh first

```
. install/setup.bash
ros2 launch load_nodes ros2_real.launch.py
```

8. mocap2mav module:
```
cd ~/mocap2mav
source setting_test.sh
source build_package.sh
./app_start.sh
real
```


The other terminals don't change wrt SITL (1. does not exist in this kind of tests)

## Mocap lab on the Pi (real drone)

### Environment
In every terminal on the Pi, from the workspace (no absolute paths needed, it finds itself):
```bash
cd vision_dashing_ws
source mocap_environment.sh      # ROS 2 + workspace, M2M_MODE=1 (mocap)
ros2 launch load_nodes ros2_mocap.launch.py mission_list:=list_mocap_home.txt
```
`mocap_optitrack` starts only after `time_synchro_gps_sys` has set the clock from GPS
and exited, plus `mocap_after_gps_sync_s` (default 2 s): it needs a GPS fix.

### Letting the GPS sync set the clock (once, and after rebuilding it)
`time_synchro_gps_sys` sets the Pi clock with `clock_settime`, which needs the
`cap_sys_time` capability (instead of running it with sudo). A program with a
capability ignores `LD_LIBRARY_PATH`, so the ROS libraries it uses must also be
registered with the system loader. `pi_time_sync_setup.sh` does both:
```bash
cd vision_dashing_ws
./pi_time_sync_setup.sh          # asks for the sudo password
```
Run it again after every `colcon build` of `time_synchro_gps_sys` (the rebuilt binary
loses the capability) or of `px4_msgs`.

What it does, if you prefer it by hand:
1. Writes the library folders to `/etc/ld.so.conf.d/ros2_marea.conf` (one path per line):
   ```
   /opt/ros/humble/lib
   /opt/ros/humble/lib/aarch64-linux-gnu
   <workspace>/install/px4_msgs/lib
   ```
   (`<workspace>` = the full path of `vision_dashing_ws`, e.g. `/home/pi/MareaUav/vision_dashing_ws`.)
2. Applies it: `sudo ldconfig`
3. Gives the node the capability:
   `sudo setcap cap_sys_time+ep install/time_synchro_gps_sys/lib/time_synchro_gps_sys/time_synchro_gps_sys_main`
4. Checks: `getcap <that binary>` shows `cap_sys_time=ep`, and
   `env -u LD_LIBRARY_PATH ldd <that binary> | grep "not found"` prints nothing.

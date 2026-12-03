# labbot
Repository branch containing complete ROS2 workspace for LabBot robot as a part of Master’s degree thesis at year 2025, migrated to ROS2 Lyrical Luth.

Title: Implementation of the Labbot mobile robot controller in the ROS2 system

Workspace contains package source files for custom labbot_interfaces, Orbbec Astra Camera ROS2 driver adapted to ROS2 Lyrical Luth and micro-ROS agent, to make work easier and more consistent.

In order to use the workspace firstly ROS2 Lyrical Luth is necessary to be installed (Ubuntu 26.04 LTS is recommended operating system as stated by Tier 1 platform list of ROS2).

# LabBot driver topics
The topics used in micro-ROS robot driver are described as follows:
- **/cmd_vel** – `geometry_msgs/msg/Twist.msg`, subscribed, linear and angular velocity used for mobile robot control
- **/labbot/battery_state** – `labbot_interfaces/msg/BatteryArray.msg`, published, custom battery state containing identification, type, voltage, current, remaining charge, tresholds and flags
- **/labbot/bumper_state** – `labbot_interfaces/msg/BumperArray.msg`, published, bumper array flags and activation times
- **/labbot/controller_state** – `labbot_interfaces/msg/ControllerStateAray.msg`, published, array of LabBot PID controllers state described in **labbot_interfaces** package
- **/labbot/mcu_temperature** – `std_msgs/msg/Float32.msg`, published current MCU temperature
- **/labbot/motor_state** – `sensor_msgs/msg/JointState.msg`, published, message containing array of motor identification, position, speed and current, used in **robot_state_publisher**
- **/odom** – `nav_msgs/msg/Odometry.msg`, published, odometry message containing **odom-base_footprint** relations and estimated position, orientation and robot velocities

# LabBot driver services
Services prepared for robot hardware interaction and their call examples are described as follows:
- **/labbot/get_controller** – `labbot_interfaces/srv/GetController.srv`, used for reading choosen PID controller settings
```
ros2 service call /labbot/get_controller labbot_interfaces/srv/GetController "{controller_id: 0}"
```
- **/labbot/set_controller** – `labbot_interfaces/srv/SetController.srv`, service used for changing choosen PID controller settings
```
ros2 service call /labbot/set_controller labbot_interfaces/srv/SetController "{controller_id: 0, controller_setting: {active: false, k_p: 0.0, k_i: 0.0, k_d: 0.0, val_max: 0.0, val_min: 0.0, multiplier: 0.0}}"
```
- **/labbot/isolate_bumper** – `labbot_interfaces/srv/IsolateBumper.srv`, service allowing deactivation of choosen bumper in safety functions
```
ros2 service call /labbot/isolate_bumper labbot_interfaces/srv/IsolateBumper "{bumper_id: 0, active: True}"
```
- **/labbot/reset_bumper** – `labbot_interfaces/srv/ResetAlarm.srv`, service resetting bumper activation state
```
ros2 service call /labbot/reset_bumper labbot_interfaces/srv/ResetAlarm
```
- **/labbot/reset_overcurrent** – `labbot_interfaces/srv/ResetAlarm.srv`, service resetting overcurrent state for robot drive motors
```
ros2 service call /labbot/reset_overcurrent labbot_interfaces/srv/ResetAlarm
```

# ROS2 Lyrical Luth installation
To install using official instruction is recommended (ros-lyrical-ros-base is enough on LabBot, ros-lyrical-desktop on remote station):
https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debs.html

After ROS2 installation it is worth to source ROS2 environment permanently:
```
echo "source /opt/ros/lyrical/setup.bash" >> ~/.bashrc
```

# ROS2 workspace preparation
In order to provide seamless workspace integration it is recommended to clone this branch into ``/home/user-name/`` as ``labbot_ws``:
```
cd ~
git clone https://github.com/LRMPUT/labbot --branch ROS2-Lyrical labbot_ws
cd labbot_ws
```

# Camera libuvc installation
Camera installation according to official repository https://github.com/orbbec/ros2_astra_camera. Scripts wraps official instructions to install dependencies, build the libuvc library and apply USB rules to the camera.
```
bash install_dependencies.sh
```

# Dependencies installation
All packages used by launch files (Nav2, slam_toolbox, robot_localization, depthimage_to_laserscan, xacro, joy, teleop_twist_joy, image_transport plugins) are installed with rosdep:
```
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```
Error `Cannot locate rosdep definition for [microxrcedds_agent]` can be ignored.

On remote station additionally install Rviz2 and image transport plugins:
```
sudo apt install ros-lyrical-rviz2 ros-lyrical-compressed-image-transport ros-lyrical-compressed-depth-image-transport
```

# Building the workspace
Inside the workspace root folder, use `colcon build` tool and source the installation. LabBot computer has 4 GB RAM, so packages are built one at a time:
```
export MAKEFLAGS="-j2"
colcon build --symlink-install --parallel-workers 1
echo "source ~/labbot_ws/install/setup.bash" >> ~/.bashrc
```

# Environment variables
LabBot and remote station must use the same ROS domain and Fast DDS transport (LARGE_DATA is required for camera images over WiFi):
```
echo "export ROS_DOMAIN_ID=7" >> ~/.bashrc
echo "export FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA" >> ~/.bashrc
source ~/.bashrc
ros2 daemon stop
```
To allow **joy** on remote station to read the gamepad, user must be in the `input` group (log in again after the command):
```
sudo usermod -aG input $USER
```

# Logging to LabBot computer
In order to connect to LabBot computer, firstly remote station must be connected to **jerry-hotspot** network:
- SSID: **jerry-hotspot**
- PASS: **lrm-jerry**

To log remotely to LabBot use SSH tool and the following:
- IPV4: **10.42.0.1**
- USER: **jerry**
- PASS: **jerry**
```
ssh jerry@10.42.0.1
```

# Start LabBot robot driver base
This launch file is started automatically with system initialization. In order to prepare LabBot for work this launch file starts the following driver modules:
- **micro_ros_agent** -- communication base for microcontroller-computer using USB-CDC, communication config should not be changed, but if necessary use ``labbot_package/launch/local_start_drivers.launch.xml``
- **robot_state_publisher** -- publishing transform tree (TF) and wheel position, tool uses URDF robot config ``labbot_package/urdf/labbot.xacro``
- **robot_localization** -- linking **odom** frame with robot **base_footprint** frame, config can be edited in ``labbot_package/config/localization_config.yaml``
- **Orbbec Astra RGB-D** camera driver -- starting camera ROS2 driver with predefined configuration in Astra camera launch file
- **image compression** -- republishing camera images as ``/camera/color/image_raw/compressed`` and ``/camera/depth/image_raw/compressedDepth``, started from ``labbot_package/launch/local_start_image_compression.launch.xml``
- **depthimage_to_laserscan** -- converting camera data to **LaserScan**
- **slam_toolbox** -- generating environment map in real time, SLAM config is located in ``labbot_package/config/slam_config.yaml``

To start it manually (stop the service first):
```
sudo systemctl stop labbot_drivers.service
ros2 launch labbot_package local_start_drivers.launch.xml
```
STM32 board must connect after micro-ROS agent is running: about 10 s after the driver start press **RESET** on the board. To check if the driver works:
```
ros2 daemon stop
ros2 node list
ros2 topic hz /odom
```

# Start LabBot navigation type locally
In order to allow robot movement two navigation scripts are available. Only one script should be used at once.

To provide manual control of the robot with teleoperation node use the local script starting **teleop_twist_joy** that should be paired with **joy** started on remote computer:
```
ros2 launch labbot_package local_start_teleop.launch.xml  # started on LabBot
```
Another navigation script uses **Nav2** package for autonomous navigation that reads **Nav2 Goal** poses and perform the motion. Nav2 config is placed in ``labbot_package/config/nav2_config.yaml``, the package uses **slam_toolbox**.
```
ros2 launch labbot_package local_start_nav2.launch.xml  # started on LabBot
```

# Start robot visualization and necessary controllers remotelly
In order to interact with the robot two Rviz2 launch files exist in the package, files should be matched with launched navigation type.

To start **joy** and **rviz2** config showing robot state, localization and SLAM map generation use:
```
ros2 launch labbot_package remote_rviz2_teleop.launch.xml  # started on remote station
```
To start Rviz2 config containing necessary **Nav2** controllers use:
```
ros2 launch labbot_package remote_rviz2_navigation.launch.xml  # started on remote station
```
Camera image in Rviz2: add **Image** display for ``/camera/color/image_raw`` with transport **compressed** and QoS reliability **Best Effort**.

If remote station runs other ROS2 distribution than Lyrical, use Lyrical Docker container with host network and access to the gamepad (``/dev/input``):
```
xhost +local:docker
docker run -it --name lyrical_net --network host --privileged -v /dev/input:/dev/input -v /run/udev:/run/udev:ro -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix -v ~/labbot_ws:/ws ros:lyrical bash
```
Later starts of the container:
```
xhost +local:docker
docker start -ai lyrical_net
```

# Extending LabBot startup functionality
In order to provide automatic startup of chosen launch files Ubuntu **systemctl** can be used. Simple usage will be described using **local_start_drivers.launch.xml**, which is started with LabBot computer system.

To create necessary system service, a text file should be created first.
```
sudo vim /etc/systemd/system/labbot_drivers.service
```
Example service file using desired launch file is described in the following way:
```
[Unit]
Description=LabBot drivers startup
After=network-online.target
Wants=network-online.target

[Service]
User=jerry
WorkingDirectory=/home/jerry
Environment=ROS_DOMAIN_ID=7
Environment=FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
ExecStart=/bin/bash -c 'source /opt/ros/lyrical/setup.bash && source /home/jerry/labbot_ws/install/setup.bash && exec ros2 launch labbot_package local_start_drivers.launch.xml'
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
```
It is important to source ROS2 installation and LabBot workspace before launching driver start script. After preparing service file the service boot startup should be enabled:
```
sudo systemctl daemon-reload
sudo systemctl enable labbot_drivers.service
```
Service can be started and stopped manually:
```
sudo systemctl start labbot_drivers.service
sudo systemctl stop labbot_drivers.service
```
To check the status of prepared service:
```
systemctl status labbot_drivers.service --no-pager
journalctl -u labbot_drivers.service -f
```

# Netplan config example for connecting LabBot to wider network
To provide alternative WiFi connection Ubuntu **netplan** example can be used. LabBot computer is prepared to initialize this connection first, and if connection fails **jerry_hotspot** is activated.
```
network:
  version: 2
  wifis:
    NM-ae0cdb0a-5b4e-448e-8882-a76bd0b636ae:
      renderer: NetworkManager
      match:
        name: "wlp2s0"
      addresses:
      - "STATIC_IP/SUBNET_MASK"
      dhcp6: true
      ipv6-address-generation: "stable-privacy"
      access-points:
        "NETWORK_SSID":
          auth:
            key-management: "psk"
            password: "NETWORK-PASS"
          networkmanager:
            uuid: "ae0cdb0a-5b4e-448e-8882-a76bd0b636ae"
            name: "NETWORK-SSID"
            passthrough:
              connection.autoconnect-priority: "2"
              connection.autoconnect-retries: "5"
              connection.timestamp: "1757276036"
              ipv4.address1: "STATIC_IP/SUBNET_MASK,GATEWAY"
              ipv4.method: "manual"
              ipv6.ip6-privacy: "-1"
              proxy._: ""
      networkmanager:
        uuid: "ae0cdb0a-5b4e-448e-8882-a76bd0b636ae"
        name: "NETWORK-SSID"
```
# Additional time synchronization if necessary
```
sudo date -s "$(ssh jerry@10.42.0.1 'date --utc +%Y-%m-%d\ %H:%M:%S')"
```

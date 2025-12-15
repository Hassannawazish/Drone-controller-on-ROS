


## Project Overview

The project the based on a research paper in which the Sliding Mode Control in implemented. The paper develops a sliding mode controller for a quadrotor with the goal of achieving robust altitude and attitude tracking even when disturbances are present. The used quadrotors are nonlinear, unstable, and sensitive to uncertainties, which motivates using SMC instead of relying only on PID/LQR/fuzzy methods. They present the standard 12-state model with translational and rotational dynamics, where the four inputs 𝑈1,𝑈2,𝑈3,𝑈4 correspond to total thrust and the moments that shape roll, pitch, and yaw. They also relate these inputs to the rotor speeds Ω1 to Ω4, clarifying how thrust are physically generated. 
 SMC design is straightforward to implement because it can be viewed as a PD controller augmented with a robust switching/boundary-layer term, yet it offers improved disturbance rejection in the nonlinear quadrotor setting.

---

## Table of Contents

1. [Introduction](#introduction)
2. [Workflow](#workflow)
   - Control Workflow
   - Hector Drone Topics
   - 8 Shape Trajectory Follower
3. [Gazebo Simulation](#Gazebo_Simulation)
4. Hardware Implementation using Parrot AR Drone(#Hardware)
   - Communication with AR drone.
   - AR drone test flight. 
   - Trajectory Following using AR drone
6. [References](#references)

---

## 1. Introduction

The goal of this project is to understand the Sliding Mode Control, Drone Simulations and hardware testing of the Robot which is valueable for robots to work in robost environment.

---

## Workflow

### 2.a Control Workflow

# Sliding Mode Control for Drone using ROS1

We developed a ROS-based Python node to control a simulated Hector quadrotor and make it follow a smooth Trajectory shape as eight (8-shaped) trajectory. The trajectory tracking is achieved using a Sliding Mode Controller (SMC) implemented in the outer position control loop. At each control iteration, the desired position of the quadrotor along the predefined 8-shaped path is computed and compared with the actual position obtained from odometry. Based on this comparison, a corrected position setpoint is generated and published, forcing the quadrotor to converge back to the desired trajectory.

In addition to real-time control, both the desired and actual trajectories are logged during flight execution. After completing the trajectory, the recorded data is saved to a CSV file and plotted. This allows both visual and quantitative evaluation of the tracking performance of the controller.

At the beginning of the script, global variables are defined to represent the current state of the quadrotor, including position, orientation, and linear velocities. The position of the quadrotor in the world frame is expressed as:

                    p=(x,y,z)
                    
and the corresponding linear velocities are given by:

                 p˙​=(x˙,y˙​,z˙)

These states are continuously updated by subscribing to the ROS topic /ground_truth/state, which provides an Odometry message. Within the odometry callback function, the position is directly extracted from the pose field. The orientation is provided as a quaternion and converted into Euler angles using the tf library, from which only the yaw angle is used. The linear velocities are obtained from the twist field of the odometry message. This feedback information is essential for computing both position and velocity errors required by the controller.

The desired trajectory is defined as a Trajectory shape as eight path in the horizontal plane while maintaining a constant altitude. The desired position components are defined as:

               xd​(t)=Asin(ωt)
               yd​(t)=Bsin(2ωt)
               zd​(t)=h

where 
𝐴 and B are the trajectory amplitudes in the x and y directions, respectively, ω is the angular frequency controlling the speed of motion, and 
h is the constant flight altitude. The factor 2ω in the y-direction causes the quadrotor to complete two oscillations in y for every one oscillation in 
x, resulting in a sideways Trajectory shape as eight shape.

The desired velocities are obtained analytically by differentiating the position equations:

                       x˙d​(t)=Aωcos(ωt)
                       y˙​d​(t)=2Bωcos(2ωt)
                       z˙d​(t)=0

The position error and velocity error are defined as:

                      e=xd​−x,e˙=x˙d​−x˙

with similar expressions for the y and z axes, Using these errors, the sliding surface for each axis is defined as:
             s=e˙+λe
where 
λ is a positive constant that determines the convergence rate of the error dynamics. Different values of  λ are selected for the horizontal and vertical directions to account for their distinct dynamic characteristics.

The control law consists of two main components: an equivalent control term and a sliding mode (robust) control term.
The equivalent control term resembles a classical PD controller and is expressed as:
            ueq​=Kp​e+Kd​e˙
 where Kp and Kd are the proportional and derivative gains, respectively. This term provides smooth tracking under nominal operating conditions.

 To enhance robustness against disturbances and modeling uncertainties, a sliding mode term is added:
           usmc​=k∣s∣+δs
  Here, k is the sliding gain and δ is a small positive constant used to smooth the discontinuous sign function. This formulation reduces chattering while preserving the robustness characteristics of sliding mode control.
  
  Rather than directly commanding forces or accelerations, a corrected position setpoint is generated by adding the control action to the desired trajectory:
  
                  cx​=xd​+ueq,x​+usmc,x​
                  cy​=yd​+ueq,y​+usmc,y​
                  cz​=zd​+ueq,z​+usmc,z​​

This corrected setpoint is published as a PoseStamped message to the /command/pose topic in the "world" reference frame. The yaw angle is kept fixed at zero by publishing a neutral quaternion:
         q=(0,0,0,1)
This ensures that the quadrotor follows the trajectory without rotating its heading.


During execution, both the desired and actual x–𝑦 positions are logged along with their corresponding time stamps. Once the trajectory duration is reached, the controller stops sending new setpoints, and the logged data is saved to a CSV file. Finally, the actual trajectory is plotted against the desired Trajectory shape as eight path using equal axis scaling. A close overlap between the two trajectories indicates good tracking accuracy and reduced steady-state error, demonstrating the effectiveness of the proposed sliding mode control approach.

The code workflow is given in image below,

![Image description](data/block.jpg)

### 2.b Hector Drone Installation and Topics
We decided to control the drone using the similar technique and do the simulation on ROS1.
For the testing we already have used Hector Drone Package. First downloaded and built the package and installed the dependencies using commands given below.

```bash
$ cd ~/catkin_ws/src
$ git clone https://github.com/tu-darmstadt-ros-pkg/hector_quadrotor.git
$ catkin_make
$ source install/setup.bash
```
Install Dependencies according to the ubuntu version here is an example below

```bash
$ sudo apt install ros-humble-xacro ros-humble-joint-state-publisher-gui ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control ros-humble-rviz2 ros-humble-teleop-twist-keyboard 
```
For testing and doing simulation scripts we need to know about the topcis published by the hector drone so we can use then for our ROS NODE.

Using ros topic list command we can see the topics. As given below,

action/landing/cancel 
/action/landing/feedback 
/action/landing/goal 
/action/landing/result 
/action/landing/status 
/action/pose/cancel 
/action/pose/feedback 
/action/pose/goal 
/action/pose/result 
/action/pose/status 
/action/takeoff/cancel 
/action/takeoff/feedback 
/action/takeoff/goal 
/action/takeoff/result 
/action/takeoff/status 
/aerodynamics/wrench 
/altimeter 
/altimeter/parameter_descriptions 
/altimeter/parameter_updates 
/clicked_point 
/clock 
/cmd_vel 
/command/attitude 
/command/motor 
/command/pose 
/command/pose_marker 
/command/thrust 
/command/twist 
/command/twist_limit 
/command/wrench 
/command/yawrate 
/controller/attitude/pitch/parameter_descriptions 
/controller/attitude/pitch/parameter_updates 
/controller/attitude/pitch/state 
/controller/attitude/roll/parameter_descriptions 
/controller/attitude/roll/parameter_updates 
/controller/attitude/roll/state 
/controller/attitude/yawrate/parameter_descriptions 
/controller/attitude/yawrate/parameter_updates 
/controller/attitude/yawrate/state 
/controller/position/x/parameter_descriptions 
/controller/position/x/parameter_updates 
/controller/position/y/parameter_descriptions 
/controller/position/y/parameter_updates 
/controller/position/yaw/parameter_descriptions 
/controller/position/yaw/parameter_updates 
/controller/position/z/parameter_descriptions 
/controller/position/z/parameter_updates 
/controller/velocity/x/parameter_descriptions 
/controller/velocity/x/parameter_updates 
/controller/velocity/x/state 
/controller/velocity/y/parameter_descriptions 
/controller/velocity/y/parameter_updates 
/controller/velocity/y/state 
/controller/velocity/z/parameter_descriptions 
/controller/velocity/z/parameter_updates 
/controller/velocity/z/state /diagnostics 
/estop /fix /fix/position/parameter_descriptions 
/fix/position/parameter_updates 
/fix/status/parameter_descriptions 
/fix/status/parameter_updates 
/fix/velocity/parameter_descriptions 
/fix/velocity/parameter_updates 
/fix_velocity /front_cam/camera/camera_info /front_cam/camera/image /front_cam/camera/image/compressed /front_cam/camera/image/compressed/parameter_descriptions /front_cam/camera/image/compressed/parameter_updates /front_cam/camera/image/compressedDepth /front_cam/camera/image/compressedDepth/parameter_descriptions /front_cam/camera/image/compressedDepth/parameter_updates /front_cam/camera/image/theora /front_cam/camera/image/theora/parameter_descriptions /front_cam/camera/image/theora/parameter_updates /front_cam/parameter_descriptions /front_cam/parameter_updates /gazebo/link_states /gazebo/model_states /gazebo/parameter_descriptions /gazebo/parameter_updates /gazebo/performance_metrics /gazebo/set_link_state /gazebo/set_model_state /ground_truth/state /ground_truth_to_tf/euler /ground_truth_to_tf/pose /initialpose /joint_states /joy /joy/set_feedback /magnetic /magnetic/parameter_descriptions /magnetic/parameter_updates /map /map_updates /move_base_simple/goal /pressure_height /raw_imu /raw_imu/accel/parameter_descriptions /raw_imu/accel/parameter_updates /raw_imu/bias /raw_imu/rate/parameter_descriptions /raw_imu/rate/parameter_updates /raw_imu/yaw/parameter_descriptions /raw_imu/yaw/parameter_updates /rosout /rosout_agg /scan /sonar_height /sonar_height/parameter_descriptions /sonar_height/parameter_updates /tf /tf_static /trajectory /wind


### 3.c Afinity or 8 Shape Trajectory Follower

After installation the Hector Drone Repository we have to open the Gazeebo and visualize the drone into the simulation environment. For that we have to open multiple terminals.

#### Terminal 1

```bash
$ catkin_make
$ source ~/catkin_ws/devel/setup.bash
$ roslaunch hector_quadrotor_demo indoor_slam_gazebo.launch
```

This command will launch the gazebo and RVIZ both and you would be able to the drone at the ground in Gazebo environment.
In Gazeebo we have 

![Image description](data/drone.jpeg)

#### Terminal 2

```bash
$ source ~/catkin_ws/devel/setup.bash
$ rosservice call /enable_motors true
$ rosrun hector_drone takeoff.py
```
It will run the SMC based drone controller script. It will generate a CSV file of ODOM data and yaw/pitch/roll as well available here data/drone_8shape_log_smc.csv
And gives the results given below.

![Image description](data/trajectory.jpeg)

![Image description](data/plot_errors.png)

![Image description](data/plot_position_time.png)

![Image description](data/plot_sliding_surfaces.png)

![Image description](data/plot_xy.png)


## Gazebo_Simulation
### 3. Gazebo Simulation
The drone works well in gazeebo and followed the make the trajectory succesfully. As shown below in the video.

[![Watch the video](https://img.youtube.com/vi/PubKzWkVMsU/maxresdefault.jpg)](https://youtu.be/PubKzWkVMsU)

## Hardware
We have used AR drone because it will available in our LAB.
## Hardware Implementation using Parrot AR Drone
### 4.a Communication with AR drone

**Hardware Required**

Parrot AR.Drone (1.0 or 2.0) + battery (charged) + charger.

A laptop with a 2.4 GHz Wi-Fi adapter (AR.Drone uses Wi-Fi).

A clear indoor space (or outdoor only where legal), flat takeoff surface

Strongly recommended: prop guards, eye protection, keep people/pets away

**Connect your PC to the drone Wi-Fi**

Power ON the drone.

On your PC, connect to the drone’s Wi-Fi (often like ardrone2_xxxx).

Verify connection

```bash
ping -c 3 192.168.1.1
```
### 4.b AR drone test flight

Install the library for AR 

```bash
python3 -m venv ardrone_venv
source ardrone_venv/bin/activate
pip install pyardrone
```
After that we used Python script: take off, go up a bit, hover, land.

```bash
python3 takeoff_up_land.py
```
### 4.c Trajectory Following using AR drone
AFter testing we tried to use the SMC based control. But it couldnt worked very well. But it worked.
It is shown in the video given below.

[![Watch the video](https://img.youtube.com/vi/dmvj9D09hdg/maxresdefault.jpg)](https://youtu.be/dmvj9D09hdg)

## References

[1] [https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html](https://en.wikipedia.org/wiki/Parrot_AR.Drone)

[2] https://rcdrone.top/blogs/articles/complete-guide-to-drone-remote-controllers-terminology-protocols-frequencies-channel-mapping-and-practical-recommendations-2025-edition

[3] https://www.flyeye.io/drone-technology-flight-control-systems/

[4] [https://opencv.org/](https://www.hectodrone.dk/)

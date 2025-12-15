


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
   - Gazebo Simulation
3. [Implementation](#implementation)
4. [Results](#results)
5. [Mathematics](#mathematics)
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

In Drone we have 
![Image description](data/drone.jpeg)



### 2.b Hectro Drone Topics
For the calibration and testing we have used Hector Drone Package. First downloaded and built the package and installed the dependencies using commands given below.
![Image description](data/calibration.png)
```bash
$ mkdir catkin
```

 We decided to control the drone using the similar technique and do the simulation on ROS1.

### 3.c Afinity or 8 Shape Trajectory Follower
![Image description](data/trajectory.jpeg)

### 3.d Gazebo Simulation
The drone works well in gazeebo and followed the make the trajectory succesfully. As shown below in the video.

[![Watch the video](https://img.youtube.com/vi/PubKzWkVMsU/maxresdefault.jpg)](https://youtu.be/PubKzWkVMsU)






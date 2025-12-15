# Sliding Mode Control for Drone using ROS1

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


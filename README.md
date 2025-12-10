# Drone-controller-on-ROS
Drone Simulation using ROS1.


The paper develops a sliding mode controller for a quadrotor with the goal of achieving robust altitude and attitude tracking even when disturbances are present. The used quadrotors are nonlinear, unstable, and sensitive to uncertainties, which motivates using SMC instead of relying only on PID/LQR/fuzzy methods. 

 They present the standard 12-state model with translational and rotational dynamics, where the four inputs 𝑈1,𝑈2,𝑈3,𝑈4 correspond to total thrust and the moments that shape roll, pitch, and yaw. They also relate these inputs to the rotor speeds Ω1 to Ω4, clarifying how thrust are physically generated. 



 SMC design is straightforward to implement because it can be viewed as a PD controller augmented with a robust switching/boundary-layer term, yet it offers improved disturbance rejection in the nonlinear quadrotor setting.

 We decided to control the drone using the similar technique and do the simulation on ROS1.

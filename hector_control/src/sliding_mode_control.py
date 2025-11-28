#!/usr/bin/env python3

import rospy
import math
import csv
import matplotlib.pyplot as plt
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty
import tf.transformations as tf

# ==============================
# Global state (position + velocity)
# ==============================
x_current = 0.0
y_current = 0.0
z_current = 0.0
yaw_current = 0.0

x_dot_current = 0.0
y_dot_current = 0.0
z_dot_current = 0.0

# For logging
actual_x = []
actual_y = []
desired_x = []
desired_y = []
time_list = []

# Trajectory end time (seconds)
TRAJ_DURATION = 40.0    # Adjust speed/length of the 8-shape

# ==============================
# Sliding-mode control parameters
# (outer-loop position SMC on x, y, z)
# ==============================
# PD gains (equivalent control part)
KP_POS = 1.0
KD_POS = 0.2

# Sliding-surface lambdas (s = e_dot + lambda * e)
LAMBDA_XY = 1.5
LAMBDA_Z = 2.0

# SMC discontinuous gains (u_D = k_smc * s / (|s| + delta))
K_SMC_XY = 0.5
K_SMC_Z = 0.5

# Small numbers to smooth sign(s) (reduce chattering)
DELTA_XY = 0.05
DELTA_Z = 0.05


# ==============================
# Motor enable
# ==============================
def enable_motors():
    pub = rospy.Publisher("/enable_motors", Empty, queue_size=1)
    rospy.sleep(1.0)
    pub.publish(Empty())
    rospy.loginfo("[MOTORS] Motors enabled.")


# ==============================
# Odometry callback
# ==============================
def odom_callback(msg):
    global x_current, y_current, z_current, yaw_current
    global x_dot_current, y_dot_current, z_dot_current

    # Position
    x_current = msg.pose.pose.position.x
    y_current = msg.pose.pose.position.y
    z_current = msg.pose.pose.position.z

    # Orientation (yaw)
    quat = msg.pose.pose.orientation
    q = [quat.x, quat.y, quat.z, quat.w]
    _, _, yaw_current = tf.euler_from_quaternion(q)

    # Linear velocities in world frame
    x_dot_current = msg.twist.twist.linear.x
    y_dot_current = msg.twist.twist.linear.y
    z_dot_current = msg.twist.twist.linear.z


# ==============================
# Helper: SMC term u_D = k * s / (|s| + delta)
# ==============================
def smc_term(s, k, delta):
    return k * s / (abs(s) + delta)


# ==============================
# Main 8-shape trajectory function with SMC
# ==============================
def drone_figure_eight(A, B, omega, height):

    rospy.init_node("hector_drone_figure8_smc")

    rospy.Subscriber("/ground_truth/state", Odometry, odom_callback)
    pose_pub = rospy.Publisher("/command/pose", PoseStamped, queue_size=10)

    enable_motors()
    rospy.sleep(1.0)

    rate = rospy.Rate(30)
    start_time = rospy.Time.now().to_sec()

    while not rospy.is_shutdown():
        t = rospy.Time.now().to_sec() - start_time

        # Stop condition
        if t >= TRAJ_DURATION:
            rospy.loginfo("[DONE] Trajectory complete. Stopping robot.")
            break

        # ==========================
        # Desired 8-shape trajectory
        # ==========================
        # Position
        x_d = A * math.sin(omega * t)
        y_d = B * math.sin(2.0 * omega * t)
        z_d = height

        # First derivatives of desired trajectory
        x_dot_d = A * omega * math.cos(omega * t)
        y_dot_d = 2.0 * B * omega * math.cos(2.0 * omega * t)
        z_dot_d = 0.0  # constant height

        # Log desired points
        desired_x.append(x_d)
        desired_y.append(y_d)
        time_list.append(t)

        # ==========================
        # Errors and sliding surfaces
        # ==========================
        # Position error
        e_x = x_d - x_current
        e_y = y_d - y_current
        e_z = z_d - z_current

        # Velocity error
        e_dot_x = x_dot_d - x_dot_current
        e_dot_y = y_dot_d - y_dot_current
        e_dot_z = z_dot_d - z_dot_current

        # Sliding surfaces: s = e_dot + lambda * e
        s_x = e_dot_x + LAMBDA_XY * e_x
        s_y = e_dot_y + LAMBDA_XY * e_y
        s_z = e_dot_z + LAMBDA_Z * e_z

        # ==========================
        # Equivalent control (PD) + SMC term
        # ==========================
        # Equivalent (PD) part
        u_eq_x = KP_POS * e_x + KD_POS * e_dot_x
        u_eq_y = KP_POS * e_y + KD_POS * e_dot_y
        u_eq_z = KP_POS * e_z + KD_POS * e_dot_z

        # Discontinuous SMC part (smoothed sign)
        u_smc_x = smc_term(s_x, K_SMC_XY, DELTA_XY)
        u_smc_y = smc_term(s_y, K_SMC_XY, DELTA_XY)
        u_smc_z = smc_term(s_z, K_SMC_Z,  DELTA_Z)

        # Total correction added to desired position
        cx = x_d + u_eq_x + u_smc_x
        cy = y_d + u_eq_y + u_smc_y
        cz = z_d + u_eq_z + u_smc_z

        # Log actual points
        actual_x.append(x_current)
        actual_y.append(y_current)

        # ==========================
        # Publish position setpoint
        # ==========================
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "world"

        pose.pose.position.x = cx
        pose.pose.position.y = cy
        pose.pose.position.z = cz

        # Keep yaw = 0
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = 0.0
        pose.pose.orientation.w = 1.0

        pose_pub.publish(pose)

        rate.sleep()

    rospy.loginfo("[STOP] Holding last position / stopping setpoints.")
    save_and_plot()


# ==============================
# Save CSV + Plot trajectory
# ==============================
def save_and_plot():

    # -------------------------
    # SAVE CSV
    # -------------------------
    csv_path = "/home/roboticslab/drone_8shape_log_smc.csv"

    # Make sure lengths match
    N = min(len(time_list), len(actual_x), len(desired_x), len(desired_y), len(actual_y))

    with open(csv_path, "w") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "x_actual", "y_actual", "x_desired", "y_desired"])
        for i in range(N):
            writer.writerow([time_list[i], actual_x[i], actual_y[i],
                             desired_x[i], desired_y[i]])

    rospy.loginfo(f"[CSV] Saved trajectory log to: {csv_path}")

    plt.figure(figsize=(8, 6))
    plt.plot(actual_x[:N], actual_y[:N], label="Actual Trajectory (SMC)", linewidth=2)
    plt.plot(desired_x[:N], desired_y[:N], '--', label="Desired 8-Shape", linewidth=2)

    plt.title("Hector Quadrotor 8-Shape Trajectory Tracking (Sliding Mode Control)")
    plt.xlabel("X (meters)")
    plt.ylabel("Y (meters)")
    plt.grid(True)
    plt.legend()
    plt.axis("equal")
    plt.show()

if __name__ == "__main__":
    try:
        drone_figure_eight(
            A=2.0,      # X amplitude
            B=1.5,      # Y amplitude
            omega=0.4,  # Speed of movement
            height=1.5  # Drone altitude
        )
    except rospy.ROSInterruptException:
        pass

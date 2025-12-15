#!/usr/bin/env python3

import rospy
import math
import csv
import matplotlib.pyplot as plt
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty
import tf.transformations as tf

x_current = 0.0
y_current = 0.0
z_current = 0.0
yaw_current = 0.0

actual_x = []
actual_y = []
desired_x = []
desired_y = []
time_list = []

TRAJ_DURATION = 40.0    # Adjust speed/length of the 8-shape

Kp = 1.0
Kd = 0.1

prev_ex = 0.0
prev_ey = 0.0
prev_time = None

def enable_motors():
    pub = rospy.Publisher("/enable_motors", Empty, queue_size=1)
    rospy.sleep(1.0)
    pub.publish(Empty())
    rospy.loginfo("[MOTORS] Motors enabled.")

def odom_callback(msg):
    global x_current, y_current, z_current, yaw_current

    x_current = msg.pose.pose.position.x
    y_current = msg.pose.pose.position.y
    z_current = msg.pose.pose.position.z

    quat = msg.pose.pose.orientation
    q = [quat.x, quat.y, quat.z, quat.w]
    _, _, yaw_current = tf.euler_from_quaternion(q)

def drone_figure_eight(A, B, omega, height):

    rospy.init_node("hector_drone_figure8")

    rospy.Subscriber("/ground_truth/state", Odometry, odom_callback)
    pose_pub = rospy.Publisher("/command/pose", PoseStamped, queue_size=10)

    enable_motors()
    rospy.sleep(1.0)

    rate = rospy.Rate(30)
    start_time = rospy.Time.now().to_sec()

    global prev_ex, prev_ey, prev_time

    while not rospy.is_shutdown():
        t = rospy.Time.now().to_sec() - start_time

        # Stop condition
        if t >= TRAJ_DURATION:
            rospy.loginfo("[DONE] Trajectory complete. Stopping robot.")
            break

        # 8-shape trajectory
        x_t = A * math.sin(omega * t)
        y_t = B * math.sin(2 * omega * t)
        z_t = height

        # Log desired points
        desired_x.append(x_t)
        desired_y.append(y_t)
        time_list.append(t)

        # Compute error
        ex = x_t - x_current
        ey = y_t - y_current

        # Derivative
        if prev_time is None:
            dt = 0.033
        else:
            dt = t - prev_time if t - prev_time > 0 else 0.033

        dex = (ex - prev_ex) / dt
        dey = (ey - prev_ey) / dt

        prev_ex, prev_ey = ex, ey
        prev_time = t

        cx = x_t + Kp * ex + Kd * dex
        cy = y_t + Kp * ey + Kd * dey
        cz = z_t

        actual_x.append(x_current)
        actual_y.append(y_current)

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "world"

        pose.pose.position.x = cx
        pose.pose.position.y = cy
        pose.pose.position.z = cz

        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = 0.0
        pose.pose.orientation.w = 1.0

        pose_pub.publish(pose)

        rate.sleep()

    rospy.loginfo("[STOP] Holding position.")

    save_and_plot()

def save_and_plot():
    csv_path = "/home/roboticslab/drone_8shape_log.csv"
    with open(csv_path, "w") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "x_actual", "y_actual", "x_desired", "y_desired"])
        for i in range(len(time_list)):
            writer.writerow([time_list[i], actual_x[i], actual_y[i], desired_x[i], desired_y[i]])

    rospy.loginfo(f"[CSV] Saved trajectory log to: {csv_path}")

    plt.figure(figsize=(8, 6))
    plt.plot(actual_x, actual_y, label="Actual Trajectory", linewidth=2)
    plt.plot(desired_x, desired_y, '--', label="Desired 8-Shape", linewidth=2)

    plt.title("Hector Quadrotor 8-Shape Trajectory Tracking")
    plt.xlabel("X (meters)")
    plt.ylabel("Y (meters)")
    plt.grid(True)
    plt.legend()
    plt.axis("equal")
    plt.show()

if __name__ == "__main__":
    try:
        drone_figure_eight(
            A=2.0,      
            B=1.5,     
            omega=0.4,  
            height=1.5  
        )
    except rospy.ROSInterruptException:
        pass
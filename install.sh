sudo apt update 
sudo apt install ros-noetic-desktop-full 
sudo apt install ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-plugins 
sudo apt install python3-catkin-tools

mkdir -p ~/catkin_ws/src
cd ~/catkin_ws 
catkin_make

cd ~/catkin_ws/src 
git clone https://github.com/tu-darmstadt-ros-pkg/hector_quadrotor.git

rosdep install --from-paths src --ignore-src -r -y

cd ~/catkin_ws 
catkin_make 
source devel/setup.bash

roslaunch hector_quadrotor_demo indoor_slam_gazebo.launch

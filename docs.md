


## Project Overview

ROS1 based docs for AR drones.

The very first thing you will want to be able to do when you start working with a mobile robot is to move it, right?

Well then, in this first chapter, you are going to see how you can easily move the robot by using two basic methods:

Publishing directly to topics
Using the keyboard teleop
So... let's stop talking and go for it!

Move the drone by directly publishing to topics
The first thing we need to know in order to move the drone through topics is which topics will allow us to do that, right? Let's then have a look at the topics provided by the simulation and see if we can figure it out.

```bash
$ rostopic list
```

![Image description](data/d1.png)
![Image description](data/d2.png)

Did you know? Well, there are two things you need to take into account here.

First, we have the topic that was used in order to control and send the velocity commands to the drone, which is the /cmd_vel topic. So, by publishing into this topic, we will be able to control the movement of the drone when it's in the air.

Second, we have the topics that are used in order to make the drone take off and land, which are /drone/takeoff and /drone/land. So, by publishing into these topics, we will be able to send orders to the drone so that it will take off or land, depending on the topic we publish in.

But how is that done? What do we need to publish into these topics? Let's have a look at how this works!
Terminal 1

```bash
$ rostopic info /cmd_vel
$ rostopic info /drone/takeoff
$ rostopic info /drone/land
```

![Image description](data/d3.png)
![Image description](data/d4.png)
![Image description](data/d5.png)

As you can see, we have two different types of messages here. The cmd_vel topic uses the geometry_msgs/Twist message, and the /drone/takeoff and /drone/land topics use the std_msgs/Empty message. These are the two types of messages that we will need to send to each topic in order to control the drone. So, let's have a look at these messages!

```bash
$ rosmsg show geometry_msgs/Twist
$ rosmsg show std_msgs/Empty
```

![Image description](data/d6.png)
![Image description](data/d7.png)

Let's go by parts. As you can see, the Twist message contains two vectors: one for the linear velocities, and the other one for the angular velocities. Each of these vectors has its own corresponding components in x, y, and z. So, what does this mean? This means that we can send velocity commands to the drone in different linear and angular components. For instance, if we apply a velocity in the linear x component, the drone will move forward. If we apply a velocity in the linear y component, the drone will move sideways, without turning. And so on. So, not all the fields need to be filled; just the ones that we are interested in.

On the other hand, the Empty message doesn't contain anything in it. It is, obviously, an empty message!

Now, if you want to see how you can fill these messages in order to control the drone, just follow the next exercise!

Exercise 2.1

   Execute in Terminal #1


rostopic pub /drone/takeoff [TAB][TAB]
NOTE: When you see "[TAB][TAB]" in a command, it means you need to press the tab key on your keyboard twice.

You will see something like this:



Now, you can just press enter in order to make the drone take off.

b) Execute the following command in order to generate the structure of the geometry_msgs/Twist message.

rostopic pub /cmd_vel [TAB][TAB]

![Image description](data/d8.png)

c) Now, fill in the message with the proper velocities you want to send to your robot. For this exercise, let's set the linear velocity in x to 0.5, and the angular velocity in z to 0.5 as well.

![Image description](data/d9.png)

So, by applying a linear x velocity, the drone will move forward. And by applying an angular z velocity, the drone will rotate on its axis. So, in the end, we are generating a circular movement.

d) Just press enter in order to send the message! If everything went OK, you should see the drone doing a circular movement.

THE VIDEO OF DRONE IN CIRCLE.

   Execute in Terminal #1


rostopic pub /drone/land [TAB][TAB]
g) You can continue playing a little bit with the drone and testing how the drone moves by applying velocities to the different components.

End of Exercise 2.1

Great! So you have seen how to control the drone by publishing directly to the topics. Now, let's see how else you can achieve this.

Moving the robot with the keyboard
Sometimes, it's just too cumbersome to have to publish the velocities into a topic each time we want to move the robot, and gets much more complicated when we want to execute more complex trajectories. Fortunately, there is a very good ROS program that allows us to control the movement of the robot by just using the keyboard. Sounds good, right?

In order to see how you can control the Drone with the keyboard, follow the next exercise!

Exercise 2.2

a) First of all, you will need to make the drone take off in order to be able to use the keyboard teleop program. This is a limitation existing in the keyboard teleoperation scripts. But don't worry! We are going to modify this later in the exercise.

b) Go to your workspace and execute the following command in order to download the keyboard teleoperation program.

```bash
cd ~/catkin_ws/src
git clone https://github.com/ros-teleop/teleop_twist_keyboard.git
cd ~/catkin_ws
catkin_make
source devel/setup.bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

You can now control the drone using your keyboard, as you did in the demo unit. It's quite annoying to have to manually take off and land the drone each time you want to teleoperate it, don't you think? Let's modify it then!

d) Open the teleop_twist_keyboard.py file in the IDE, and have a look at the code. You will need to modify some things in the code.

e) At the beginning of the file, add the following line to import the ROS Empty message, used for landing and taking off.

   Add to teleop_twist_keyboard.py


from std_msgs.msg import Empty
f) Next, create two new Publishers, one for landing and the other one for taking off. Add them inside the main function, right after initiating the teleop_twist_keyboard node. Create also an instance of the Empty message:

   Add to teleop_twist_keyboard.py

```bash
if __name__=="__main__":
    settings = saveTerminalSettings()

    rospy.init_node('teleop_twist_keyboard')
    # New code added
    pub_takeoff = rospy.Publisher('drone/takeoff', Empty, queue_size = 1)
    pub_land = rospy.Publisher('drone/land', Empty, queue_size = 1)
    empty_msg = Empty()
```

g) Finally, inside the while loop, add two new conditions for checking the new keys, 1 and 2, that will be used for taking off and for landing the drone.

   Add to teleop_twist_keyboard.py

```bash
while(1):
    key = getKey(settings, key_timeout)
    if key in moveBindings.keys():
        x = moveBindings[key][0]
        y = moveBindings[key][1]
        z = moveBindings[key][2]
        th = moveBindings[key][3]
    elif key in speedBindings.keys():
        speed = min(speed_limit, speed * speedBindings[key][0])
        turn = min(turn_limit, turn * speedBindings[key][1])
        if speed == speed_limit:
            print("Linear speed limit reached!")
        if turn == turn_limit:
            print("Angular speed limit reached!")
        print(vels(speed,turn))
        if (status == 14):
            print(msg)
        status = (status + 1) % 15

    # New code added
    elif key == '1':
        pub_takeoff.publish(empty_msg)
    elif key == '2':
        pub_land.publish(empty_msg)
```

Great! So now you can run again the script and try using the new keys you have set up for taking off and landing the drone! Use the key 1 for taking off and the key 2 for landing. The script is available at ar_drone folder as  teleop_twist_keyboard.py .

Control Modes
At this point, you already know all the basics for how to control the drone by sending velocity commands to it. But let me tell you one thing: this is not the only way you can control the node.

Two modes exist in which you can control a drone. The velocity mode, which is the one you have been using up until now, and the position mode. In the position mode, you can control the drone by sending space coordinates in the format (x,y,z), which will be referenced to the odometry frame. So, for instance, if you send the following coordinates (1,2,1) to the drone, the drone will automatically move and apply the required velocities in order to go to those coordinates in the world.

I think it will be better if you see how this works in an exercise. So, let's go for it!

Exercise 2.3

a) First of all, you will need to take off the drone as usual.

   Execute in Terminal #1


rostopic pub /drone/takeoff std_msgs/Empty "{}"
b) Now, you will need to switch the position control mode on. For that, you need to publish into the /drone/posctrl topic. This topic uses the std_msgs/Bool type of message.

   Execute in Terminal #1


rostopic pub /drone/posctrl std_msgs/Bool [TAB][TAB]
You will now see something like this:



So, now all you need to do is set the data variable to true inside this message. When you publish the message into the topic, the position mode will be activated.



You will see how the drone goes back to the ground, like if you published on the land topic.

b) You can now start sending coordinates to the drone. To use this mode, you have to publish to the /cmd_vel topic, just as you were doing up until now. But in this case, you will be sending coordinates instead of velocities. These coordinates will be placed in the linear velocities vector. For instance, let's send the following coordinates to the drone:


(0,0,1)
This coordinates will be written into the command, like this:

![Image description](data/d10.png)


(1,0,1)
Now, we are telling the drone to move 1 meter on the x axis.




(1,1,1)
Now, we are telling the drone to move 1 meter on the y axis.




(2,0,1)
Now, we are telling the drone to move 1 meter on the x axis, and to go back 1 meter on the y axis.




(2,0,2)
Now, we are telling the drone to move 1 meter on the z axis.



d) Do you get how it works? It's quite interesting, right? Now you can play with the drone a little in this mode, in order to completely get used to it and how it works. When you are done, you can go back to the velocity mode by publishing a message to the /drone/vel_mode topic with the data variable as true.

End of Exercise 2.3

Creating some basic trajectories
Great! So at this point, you already know all the basics for controlling a drone, using both control modes. You are now ready to start creating some simple trajectories for it. For instance, you can create a service that, when called, makes your drone execute one of the following three predefined trajectories: circle, square, or triangle.

For that, you will have to do the following:

1- Create a Service message that has a string as a request. For instance, it could have the following structure.

```bash
# request
string label
---
#response
bool navigation_successfull
string message
```

2- Create a Service Server that receives this request and, depending on the name that comes in the string (circle, square, or triangle), will reproduce one trajectory or another. You will need to define the necessary code in order to perform all of the trajectories inside this Service Server code. Also, besides executing the specified trajectory, the drone has to take off before starting the trajectory, and land after the trajectory is completed.

3- Finally, return a response indicating if the drone completed the requested trajectory successfully.

Exercise 2.4

a) Create a new package called drone_trajectories. Inside this package, create three new folders: launch, src, and srv.

b) Create the Service Server code. If you don't really know how to create a Service Server, you can have a look at the ROS Services - part 2 chapter of the ROS Basic in 5 Days Course.

For instance, you could create a class with the following three functions for controlling the drone inside your Service Server.

```bash
# function that makes the drone stop
def stop_drone(self):
  rospy.loginfo("Stopping...")
  self._move_msg.linear.x = 0.0
  self._move_msg.angular.z = 0.0
  self.publish_once_in_cmd_vel(self._move_msg)

# function that makes the drone turn
def turn_drone(self):
  rospy.loginfo("Turning...")
  self._move_msg.linear.x = 0.0
  self._move_msg.angular.z = 1.0
  self.publish_once_in_cmd_vel(self._move_msg)

# function that makes the drone move forward
def move_forward_drone(self):
  rospy.loginfo("Moving forward...")
  self._move_msg.linear.x = 1.0
  self._move_msg.angular.z = 0.0
  self.publish_once_in_cmd_vel(self._move_msg)
  ```

By combining these three functions properly, you can create any trajectory.

c) Create the required Service message. If you don't know exactly how to do this, you can have a look at the ROS Services - part 2 chapter of the ROS Basic in 5 Days Course.

d) Finally, call the Service and test that it works properly.

The solution is at drone_trajectory.py.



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


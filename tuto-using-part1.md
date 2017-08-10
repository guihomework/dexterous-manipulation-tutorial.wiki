# Tutorial 2 : Using the planning environment

## Prerequisite

### System requirements

Make sure you installed the extra packages required for this tutorial as explained in the [home page](https://github.com/guihomework/dexterous-manipulation-tutorial/wiki/)

### Robotic setup

In tutorial 2, a Shadow hand is mounted on a robot arm UR10 from Universal Robot. 

[[media/images/tuto-using/ur10-shadow.png]]

The robot_description and the full MoveIt! configuration is given in the repository. 

### Previous tutorials
It is not necessary to follow [[tutorial 1|tuto-prep-part1]] as a prerequisite, since the MoveIt! config and the robot_description are provided. It is however recommended to have a look at the robot structure of the hand to understand the groups involved

## Part 1 : Access MoveIt! capabilities by program

### Objective
  * Access all necessary MoveIt! planning capabilities via a program
  * Familiarize with planning settings

### Python API for MoveIt!

This tutorial is dedicated to the discovery of the required elements of the Python API to MoveIt! for arm and hand grasping.
For a full description of the API, visit this [link](http://docs.ros.org/kinetic/api/moveit_commander/html/namespacemoveit__commander.html)

#### API main methods overview

 * Scene interaction: `PlanningSceneInterface`
   - add / remove objects:  `add_box`, `add_mesh`, `remove_world_object`
 * Group interaction:
   - instantiation: `MoveGroupCommander(group_name)`
   - planner settings: `set_planner_id` , `set_planning_time`
   - target settings: `set_start_state_to_current_state`, `set_joint_value_target`, `set_named_target`
   - planning and execution: `go`, `pick`, `plan`, `execute`

#### Create a new application

 1. In the dexterous-manipulation-tutorial folder, create a python package depending on rospy, rospack, moveit_commander, moveit_msgs, geometry_msgs --rosdistro kinetic
 
  ```bash
catkin_create_pkg grasp_app rospy rospack moveit_commander moveit_msgs geometry_msgs
cd grasp_app/src
  ```
  
 2. Create `grasp_app.py` with your favorite editor and make it executable

  ```bash
chmod a+x grasp_app.py
  ```
  
 3. Add these basic code snippets as a base
   
  ```python
  #!/usr/bin/env python
 
  import sys
  import rospy
  import rospkg, genpy
  import yaml
  import copy
  
  from moveit_commander import RobotCommander, PlanningSceneInterface, MoveGroupCommander
  from moveit_commander import roscpp_initialize, roscpp_shutdown
  from moveit_msgs.msg import RobotState, Grasp
  from geometry_msgs.msg import PoseStamped

  if __name__ == "__main__":
      roscpp_initialize(sys.argv)
      rospy.init_node('moveit_grasp_app', anonymous=True)
      rospy.loginfo("Starting grasp app")
      # add some code here
      
      rospy.spin()
      roscpp_shutdown()
      rospy.loginfo("Stopping grasp app")
  ``` 
  
 4. Test it. 
  
  ```bash
roscore
rosrun grasp_app grasp_app.py 
  ```
  It should display `Starting grasp app`. 

#### Interact with the scene by adding a ground plane and an object

 1. Access the planning scene and the robot

  ```python
scene = PlanningSceneInterface()
rospy.sleep(1)  
  ```
  
 2. Cleaning the scene up (for subsequent calls)

  ```python
scene.remove_world_object("ground")
scene.remove_world_object("cup")
scene.remove_world_object("pen")
rospy.sleep(1)  
  ```
  
 3. Create a pose where to put objects, using the world as reference

  ```python
p = PoseStamped()
p.header.frame_id = "world"
p.pose.position.x = 0
p.pose.position.y = 0
p.pose.position.z = -0.05
p.pose.orientation.x = 0
p.pose.orientation.y = 0
p.pose.orientation.z = 0
p.pose.orientation.w = 1
  ```
  
 4. Add a flat box at the pose

  ```python
scene.add_box("ground", p, (3, 3, 0.02))
  ```
  
 5.  Access some resources given in the tutorial (cup and pen)

  ```python
rospack = rospkg.RosPack()
resourcepath = rospack.get_path('grasp_app')+"/../resources/"
  ```
  
 6. Modify the previous pose and add mesh for the cup

  ```python
p.pose.position.x = 0.7
p.pose.position.y = 0.7
p.pose.position.z = 0.0
scene.add_mesh("cup",p,resourcepath+'objects/cup.dae')
  ```
  
 7. Modify the previous pose and add mesh for the pen

  ```python
p.pose.position.x = 0.72
p.pose.position.z = 0.06
scene.add_mesh("pen",p,resourcepath+'objects/pen.dae')
  ```
  
 8. Test it, but first start the planning environment (~roslaunch shadow_ur10_moveit_config demo.launch~)

  ```bash
roslaunch sr_multi_moveit_config demo.launch robot_description:=`rospack find sr_multi_description`/urdf/right_srhand_ur10_joint_limited.urdf.xacro robot_config_file:=`rospack find sr_multi_moveit_config`/config/robot_configs/right_sh_ur10.yaml
  ```
  [[media/images/tuto-using/plannig_env.png]]
  
  Then run your application
  ```python
rosrun grasp_app grasp_app.py 
  ```
  You should see a plane, a cup and a pen inside, all added to the scene in RViz

  [[media/images/tuto-using/planning-env-objects.png]]

#### Using the group

The group class permits to access a specific group of your robot system (SRDF)

 1. Instantiate the RobotCommander class and list the available planning groups

  ```python
robot = RobotCommander()
print "Available groups: ",robot.get_group_names()
  ```
which should display 
  ```bash
Available groups:  ['rh_fingers', 'rh_first_finger', 'rh_forearm', 'rh_little_finger', 'rh_manipulator', 'rh_middle_finger', 'rh_ring_finger', 'rh_thumb', 'rh_wrist', 'right_arm', 'right_arm_and_hand', 'right_arm_and_manipulator', 'right_arm_and_wrist', 'right_hand']
```
  
 2. Initialize the arm group, set the start state to current state, and select the planner and planning time
  ```python
arm = MoveGroupCommander("right_arm")
arm.set_start_state_to_current_state()
arm.set_planner_id("RRTConnectConfigDefault") 
arm.set_planning_time(5.0)
  ```
  
 3. Set a target pose using a pre-stored pose called "ra_up" ~gamma~
  ```python
arm.set_named_target("ra_up")
  ```
  
 4. Plan the motion to the target and try it
  
  ```python
motionplan = arm.plan()
  ```
  You should see the motion plan being displayed in a loop.
  
  [[media/images/tuto-using/gamma-plantrail.png]]
  
 5. Add the execution of the previous motion plan (and try it). The execution was made possible by setting `allow_trajectory_execution` to `True` in the MoveIt! launch files.

  ```
arm.execute(motionplan)
rospy.sleep(1)
  ```
  You should see the arm in the final target posture (the motion plan is still displayed in a loop)
  
**gamma pose was removed from srdf, only ra-up remains, so picture does not match**
  [[media/images/tuto-using/gamma-succeeded.png]] 

 6. Instead of a named target, one cone also set joint values. And directly execute the plan (if valid)

  ```
arm.set_joint_value_target([0.23, -0.7, 1, 1.2, -1.3, 1.4])
arm.go()
rospy.sleep(1)
  ```
  
 7. Repeat similar steps for the hand group, using another planner, with more time
  
  ```   
hand = MoveGroupCommander("right_hand")
hand.set_start_state_to_current_state()
hand.set_planner_id("LBKPIECEkConfigDefault") 
hand.set_planning_time(10.0)
hand.set_named_target("open")
hand.go()
  ```
  ~You should see a final state like this~ 

**victory pose was removed from srdf, only pack remains, so picture does not match** 
  [[media/images/tuto-using/victory.png]]

Victory !, you finished the first part of the second tutorial

In [[next part|tuto-using-part2]] we will grasp the pen without colliding with the cup.

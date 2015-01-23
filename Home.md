# Overview

This repository contains material for several tutorials dealing with dexterous manipulation planning based on [ ![moveitlogo](http://moveit.ros.org/wordpress/wp-content/uploads/2014/01/moveit-title-small.png)](http://moveit.ros.org/) and applied to the [ Shadow Robot Hand ![shadowlogo](http://www.shadowrobot.com/wp-content/uploads/copy-Shadow-Logo.png)](http://www.shadowrobot.com)

# Content
## Packages
* hand_ik_coupling_plugin : A simplified IK solver for coupled joints written as a plugin
* kdl_coupling_extension : A library to handle coupling in IK, used by hand_ik_coupling_plugin
* kinematics_tools : A tool to publish interactive markers to control multi fingers planning state

## Download and compile the tutorial packages

* Create a catkin workspace, as an overlay of CITEC ros installation like this
```
source /vol/nirobots/ros/indigo/setup.bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
catkin_init_workspace
```
* Clone the git repository into the src folder
```
git clone https://github.com/ubi-agni/dexterous-manipulation-tutorial.git
```
* In the workspace root start the compilation (use option -j1 on the lab machines, they have too few RAM)
```
cd ..
catkin_make -j1 
```
* Source the packages
```
source devel/setup.bash
```

## Tutorials

1.  [[Preparing a dexterous planning environment|tuto-prep-part1]] 
2.  [[Using a dexterous planning environment|tuto-using]]

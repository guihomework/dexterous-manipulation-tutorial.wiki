# Overview

This repository contains material for several tutorials dealing with dexterous manipulation planning based on [ ![moveitlogo](http://moveit.ros.org/wordpress/wp-content/uploads/2014/01/moveit-title-small.png)](http://moveit.ros.org/) and applied to the [ Shadow Robot Hand ![shadowlogo](http://www.shadowrobot.com/wp-content/uploads/copy-Shadow-Logo.png)](http://www.shadowrobot.com)

# Content
## Packages
* hand_ik_coupling_plugin : A simplified IK solver for coupled joints written as a plugin
* kdl_coupling_extension : A library to handle coupling in IK, used by hand_ik_coupling_plugin
* kinematics_tools : A tool to publish interactive markers to control multi fingers planning state

## Download and compile the tutorial packages

1. Go into your catkin workspace, if you don't have one, create one following [this tutorial](http://wiki.ros.org/catkin/Tutorials/create_a_workspace)
2. Clone the git repository into the src folder

  ```
cd src
git clone https://github.com/guihomework/dexterous-manipulation-tutorial.git
  ```
3. In the workspace root start the compilation

  ```
catkin_make
  ```
  
4. Source the packages

  ```
source devel/setup.bash
  ```

## Tutorials

1.  Preparing a dexterous planning environment
    * [[Part 1|tuto-prep-part1]] handles the configuration generation using the MoveIt! wizard
    * [[Part 2|tuto-prep-part2]] handles the creation of a special IK plugin to solve kinematics for coupled joints of the Shadow Hand
2.  Using the planning environment
    * [[Part 1|tuto-using-part1]] Access MoveIt! capabilities by program
    * [[Part 2|tuto-using-part2]] Precise grasping with a dexterous hand
    * [[Part 3|tuto-using-part3]] Regrasping with obstacle avoidance
    * [[Part 4|tuto-using-part4]] Multifinger planning with interactive markers

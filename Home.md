# Overview

This repository contains material for several tutorials dealing with dexterous manipulation planning based on [ ![moveitlogo](http://moveit.ros.org/wordpress/wp-content/uploads/2014/01/moveit-title-small.png)](http://moveit.ros.org/) and applied to the [ Shadow Robot Hand ![shadowlogo](http://www.shadowrobot.com/wp-content/uploads/copy-Shadow-Logo.png)](http://www.shadowrobot.com)

# Content
## Packages
* hand_ik_coupling_plugin : A simplified IK solver for coupled joints written as a plugin
* kdl_coupling_extension : A library to handle coupling in IK, used by hand_ik_coupling_plugin
* kinematics_tools : A tool to publish interactive markers to control multi fingers planning state

## Tutorials

1.  Preparing a dexterous planning environment
    * [[Part 1|tuto-prep-part1]] handles the configuration generation using the MoveIt! wizard
    * [[Part 2|tuto-prep-part2]] handles the creation of a special IK plugin to solve kinematics for coupled joints of the Shadow Hand
2.  [[Using a dexterous planning environment|tuto-using]]

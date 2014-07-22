# Tutorial 2 : Using the planning environment
## Part 1 : Multifinger planning with interactive markers

### Objective
  * Planning multi finger motion requires multiple goal states to be defined, one goal for each fingertip.
  * One idea would be to virtually link several tips together to change the state as a set of tips.
  * Interactive markers will be used for this purpose.

### Understanding interactive markers

In the previous tutorial Interactive markers where used in RVIZ to move the end-effectors. This is a quick overview of how they work. The original tutorial to understand interactive markers is [there](http://wiki.ros.org/rviz/Tutorials/Interactive%20Markers%3A%20Getting%20Started)

#### What are interactive marker

 * Marker displayed in RVIZ, the user can interact with, changing one or more of these properties:
  - position
  - orientation
  - menu entries
 * Different types exist
  - 6 DOF (fixed or relative)

  ![image](https://raw.github.com/guihomework/dexterous-manipulation-tutorial/master/resources/images/tuto-using/marker-6dof.png)
  - 3 DOF
  - Quadracopter
  - menu

  ![image](https://raw.github.com/guihomework/dexterous-manipulation-tutorial/master/resources/images/tuto-using/marker-menu.png)
  - ... see the [Basic Control Tutorial](http://wiki.ros.org/rviz/Tutorials/Interactive%20Markers%3A%20Basic%20Controls) for all the types
 
#### How do interactive markers work
 * Structure
  - A feedback topic is published by the marker server, each message holds the property changes of the marker (event)
  - An update topic to update the marker status from the server to the display client
  ![image](https://raw.github.com/guihomework/dexterous-manipulation-tutorial/master/resources/images/tuto-using/interactive_marker_architecture.png)
 * Processing the user action is done in a callback on incoming feedback messages

### Multifinger planning concept 

   * Interfacing MoveIt with new interactive markers
    ![image](https://raw.github.com/guihomework/dexterous-manipulation-tutorial/master/resources/images/tuto-using/multifinger-marker-concept.png)
   * Instead of clicking on each single end-effector marker, the multifinger interactive marker server sends simulated clicks (feedback) to the tip markers.
   * The multifinger interactive marker server also listens to tip markers update. The state (start or goal) currently controlled is stored in the update message: 
```
rostopic echo /<rviznodename>/robot_interaction_interactive_marker_topic/update
header: 
  seq: 6
  stamp: 
    secs: 0
    nsecs: 0
  frame_id: shadow_world_frame
client_id: /<rviznodename>/
marker_name: EE:goal_fftip
control_name: move
event_type: 5
pose: 
  position: 
    x: 0.0329998359084
    y: -0.0099992249161
    z: 0.438001036644
  orientation: 
    x: 0.0
    y: 0.0
    z: 0.0
    w: 1.0
menu_entry_id: 0
mouse_point: 
  x: 0.0388541817665
  y: -0.0139917135239
  z: 0.444140136242
mouse_point_valid: True
```

### Understanding the code



### Test in demo mode

## Finger motion planning
### Perform actions with fingers or single finger
### Add object as an obstacle
### Trajectory execution



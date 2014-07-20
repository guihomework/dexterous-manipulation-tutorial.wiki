# Tutorial 1
## Part 2 : Writing an IK plugin for MoveIt
### Why not use KDL generic IK solvers ?
 * mechanic reason : KDL can solve serial chains but does not handle coupled joints. They are processed as single joint and some IK solutions are then not possible on the real robot.
 * historic reason : Even in the case of non-coupled joints, 3D IK was not accessible when the first arm_navigation config was generated for the Shadow Hand. An option to set KDL to solve position-only IK (3D IK) is now available. For historic reason, even for the thumb without coupled joints, one still uses a specific solver for 3D IK.

### Concept
 * The idea is to write a specific IK solver that handles 3D IK and coupled-joints
 * The solver will be accessible through services
 * The solver will be wrapped in a Kinematics Plugin. The original tutorial to create and integrate custom kinematics as plugins in MoveIt! can be found [here](http://moveit.ros.org/wiki/Kinematics/Custom_Plugin). A more detailed version will be shown here.

### Preparation
Because the currently used solver (sr_hand_kinematics) has a more complex API, a simpler solver will be integrated into a plugin.

1. Simplified IK with coupling

2. Base Kinematic Template

### Development

1. fill in the Kinematics Base template

### Testing

2. Query with command lines
3. Write a test 

### Integration

1. Edit the kinematics.yaml file
2. Relaunch the wizard to update
3. Test with demo mode
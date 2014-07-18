# Tutorial 1 : Preparing a dexterous planning environment
## Setting the environment for the shadow hand
### Understanding the robot description (URDF) 
  * modular structure
  * tip frame

### Creating the semantic description (SRDF) 
   - Groups
   - End-effectors

## Writing an IK plugin for MoveIt
### Why not use KDL generic IK
 * mechanic reason : coupled-joints
 * historic reason : 3D IK did not exist before, now available

### Preparation
1. Simplified IK with coupling
2. Base Kinematic Template

### Development and Testing
1. fill in Template
2. Query with command lines
3. Write a test 

### Integration
1. Edit the kinematics.yaml file
2. Relaunch the wizard to update
3. Test with demo mode
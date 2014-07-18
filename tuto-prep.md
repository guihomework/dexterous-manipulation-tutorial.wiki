# Setting up a dexterous manipulation environment for the shadow hand
## URDF and SRDF 
### Understanding the robot description (URDF) 
  * modular structure
  * tip frame
### Creating the semantic description (SRDF) 
   - Groups
   - End-effectors

# Writing an IK plugin for MoveIt
## Why not use KDL generic IK
 * mechanic reason : coupled-joints
 * historic reason : 3D IK did not exist before, now available

## Preparation
### Simplified IK with coupling
### Base Kinematic Template
### Development and Testing
  * fill in Template
  * Query with command lines
  * Write a test 
  * Integration
   - Edit the kinematics.yaml file
   - Relaunch the wizard to update
   - Test with demo mode
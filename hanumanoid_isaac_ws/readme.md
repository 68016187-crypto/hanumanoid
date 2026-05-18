# Files Description
## Overview
- there‘ll be a .usd for the robot scene and .py file that config the scene according to the config.yaml
- when using new robot, you have to setup the .usd first, then the .py file
- **plane_scene_template.usd” can be used as template for a new robot. The action graph and ground plane is already setup there, you only have to import the robot, add IMU, and edit graph path (refer to readme.md in hanumanoid_ws)

## For hanumanoid robot
- use plane_scene*
- plane_scene: original 
- plane_scene_newBaseLink: original model with IMU at baselink instead of torso
- plane_scene_V2: original urdf with joint kp & kd written in the .usd
- plane_scene_V2_stanable: original urdf with specific joint kp & kd and init pos that robot can stand when spawn 
- plane_scene_V3: new URDF (new baselink alignment)
- plane_scene_V3_2: new URDF (new baselink alignment) without transmission tag

## Simulation Setup (URDF Setup)
1) make sure you have created **config.yaml**, refer to readme.md in hanumanoid_ws
2) setup isaacsim environment (open plane_scene_template.usd). Open Isaacsim and open the scene called **plane_scene_template.usd**
```bash
isaacsim.sh
```
3) import urdf to the scene (Select the following in Options)
- set Model to **Referenced Model**
- set USD output to directory **hanumanoid_isaac_ws/Isaac_Assetsd/**. This make sure that the workspace can be upload to Github.
- set Links to **Movable Base**
- set Joint Configuration to **Stiffness**
- set Drive Type to **Force**

4) This steps depends on which scene you want to use
- follow **default plane scene** if you'll be using the default scene created in the directory.
- follow **new scene setup** if you'll be creating a new scene for your robot.


## Simulation Setup (Default plane scene)
1) close the program
2) edit python scene file **plane_scene_v3.py**
- edit the **usd_path** and **config_path** to match that of your system

3) run the scene with isaacsim.sh to check for error
```bash
isaacsim.sh -p hanumanoid_scene_v3.py
```


## Simulation Setup (for new scene)
1) setup state publisher
- add imu sensor to **baselink**
- set imu prim path at **IMU Prim** in */Action_Graph/IMU_Publisher/isaac_read_imu_node* to the IMU that was created earlier.
- set articulation root at **tagetPrim** in */Action_Graph/Robot_State_Publisher/articulation_controller* to the robot's root prim.

2) setup scene.py -> use *hanumanoid_ws/hanumanoid_isaac_ws/hanumanoid_scene_v3.py*
- edit the **usd_path** and **config_path** to match that of your system

3) run the scene with isaacsim.sh to check for error
```bash
isaacsim.sh -p hanumanoid_scene_v3.py
```
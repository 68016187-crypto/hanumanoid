import sys
import os

# --- THE NUCLEAR OPTION: Scrub system ROS paths from memory ---
# This prevents Isaac Sim from 'seeing' the incompatible Python 3.12 ROS 2 files
indices_to_remove = [i for i, p in enumerate(sys.path) if "/opt/ros/jazzy" in p]
for index in reversed(indices_to_remove):
    print(f"Removing incompatible path: {sys.path[index]}")
    sys.path.pop(index)

# --- NOW START ISAAC SIM ---
from isaacsim import SimulationApp
# Initialize the app
kit = SimulationApp({"headless": False})

# --- ENABLE THE INTERNAL BRIDGE ---
from omni.isaac.core.utils.extensions import enable_extension
enable_extension("omni.isaac.ros2_bridge")

# --- NOW IT IS SAFE TO IMPORT ---
import rclpy
from rclpy.node import Node

print("SUCCESS: rclpy imported from internal Isaac Sim library!")
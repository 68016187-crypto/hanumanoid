import sys
import os

# Clean up ROS Jazzy environment variables to prevent conflicts with Isaac Sim's internal ROS 2
for key in ['LD_LIBRARY_PATH', 'AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'PYTHONPATH']:
    if key in os.environ:
        paths = os.environ[key].split(':')
        os.environ[key] = ':'.join([p for p in paths if '/opt/ros/jazzy' not in p])

for key in ['ROS_DISTRO', 'ROS_VERSION', 'ROS_PYTHON_VERSION']:
    if key in os.environ:
        del os.environ[key]

# remove system Jazzy from sys.path
indices_to_remove = [i for i, p in enumerate(sys.path) if "/opt/ros/jazzy" in p]
for index in reversed(indices_to_remove):
    # print(f"Removing incompatible path: {sys.path[index]}")
    sys.path.pop(index)

# --- START ISAAC SIM ---
from isaacsim import SimulationApp
CONFIG = {"renderer": "RayTracedLighting", "headless": False}
simulation_app = SimulationApp(CONFIG)

import omni.usd


# --- ENABLE THE INTERNAL BRIDGE ---
from omni.isaac.core.utils.extensions import enable_extension
enable_extension("omni.isaac.ros2_bridge")
enable_extension("omni.graph.window.action")
simulation_app.update()

import rclpy
from rclpy.node import Node
from robot_scene_nav import IsaacNode
from std_msgs.msg import Bool


usd_path= '/home/whaly/hanumanoid_ws/hanumanoid_isaac_ws/hanu_a4_nav.usd'
# usd_path = '/home/whaly/hanumanoid_ws/hanumanoid_isaac_ws/hanu_a4_new_plane.usd'
omni.usd.get_context().open_stage(usd_path)
simulation_app.update()


from isaacsim.core.api import World
# world = World(stage_units_in_meters=1.0)
# physics_dt = 0.005
# render_dt = 0.005
# world.set_simulation_dt(physics_dt= physics_dt, rendering_dt= render_dt)


class IsaacSimTestNode(Node):
    def __init__(self):
        super().__init__("isaac_sim_test_node")
        
        self.world = World(stage_units_in_meters=1.0)
        physics_dt = 0.005
        render_dt = 0.005
        self.world.set_simulation_dt(physics_dt= physics_dt, rendering_dt= render_dt)

        self.test_pub = self.create_publisher(Bool, "/test_bool", 1)

        self.timer = self.create_timer(0.01, self.timer_callback)

    def timer_callback(self):
        self.world.step(render= True)
        self.test_pub.publish(Bool(data= True))



if __name__ == "__main__":
    rclpy.init(args= None)
    isaac_node = IsaacSimTestNode()

    rclpy.spin(isaac_node)
    isaac_node.destroy_node()

    rclpy.shutdown()
    simulation_app.shutdown()

# --- MAIN LOOP ---
# if __name__ == '__main__':
#     rclpy.init(args= None)
    
#     isaac_node = IsaacNode(
#         simulation_app= simulation_app,
#         robot_name= 'hanumanoid',
#         base_link_prim= '/World/hanu_a4',
#         init_pos= {
#             'position': (0, 0, 1),
#             'orientation': (1, 0, 0, 0)
#         },
#         usd_path= r'/home/whaly/hanumanoid_ws/hanumanoid_isaac_ws/hanu_a4_nav.usd',
#         config_path= f'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A4_newbaseline_for_sim.yaml',

#         # use_limit_vel= int(args.use_limit_vel)
#         use_limit_vel= 6
#     )
#     rclpy.spin(isaac_node)
    
#     isaac_node.destroy_node()
#     rclpy.shutdown()


# simulation_app.close()


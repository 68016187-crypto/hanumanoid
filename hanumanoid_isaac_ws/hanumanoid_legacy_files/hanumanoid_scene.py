from isaacsim import SimulationApp
CONFIG = {"renderer": "RayTracedLighting", "headless": False}
simulation_app = SimulationApp(CONFIG)

import threading
import numpy as np
import yaml
from time import sleep as delay
from isaacsim.core.api import World

from isaacsim.core.prims import Articulation
from isaacsim.core.utils.types import ArticulationActions
from omni.isaac.core.utils.rotations import euler_angles_to_quat 

from isaacsim.core.utils import extensions
import omni.usd

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState



######################################## IsaacSim Setups
# Enable ROS2 bridge extension
extensions.enable_extension("isaacsim.ros2.bridge")
extensions.enable_extension("omni.graph.window.action")
simulation_app.update()

# Open .usd scene
usd_path = r'/home/whaly/hanumanoid_ws/hanumanoid_isaac_ws/plane_scene.usd'
omni.usd.get_context().open_stage(usd_path)
simulation_app.update()

# Get .yaml params
# param_path = r'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_custom_DOF.yaml'
param_path = r'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config.yaml'
with open(param_path, "r") as file:
    params = yaml.safe_load(file)['hanumanoid']


######################################## World Setups
world = World(stage_units_in_meters=1.0)
world.set_simulation_dt(physics_dt= 1.0 / 200, rendering_dt= 2.0 / 200)

# stage = omni.usd.get_context().get_stage()



######################################## Functions



######################################## Setups Variables



######################################## Global Variables
robot_info = {
    'prim': '/World/hanumanoid',
    'base_link_prim': '/World/hanumanoid/base_link',
}



######################################## Stage Setups
# Add robot articulation
hanu = Articulation(prim_paths_expr= robot_info['base_link_prim'], name= 'hanumanoid')


# Initiate Functions






# Initialize physics
world.reset()
hanu.initialize()

# Set robot gain + initial pos setups
# hanu.set_gains(
#         kps= np.tile(params['rl_kp'], (1, 1)),
#         kds= np.tile(params['rl_kd'], (1, 1)),
#     )
# hanu.set_joint_position_targets(positions= np.tile(params['default_dof_pos'], (1, 1)))




######################################## Main functions    
class IsaacNode(Node):
    def __init__(self, world, hanu):
        super().__init__('isaac_node')
        
        # Isaacsim setup
        self.world = world
        self.hanu = hanu
        self.robot_setup = False
        self.main_timer = self.create_timer(0.005, self.main_timer_callback)
        
        # ros2 setup
        self.robot_command = None
        self.prev_time = 0
        self.command_sub = self.create_subscription(JointState, '/hanumanoid/joint_command', self.command_callback, 1000)
        self.robot_control_timer = self.create_timer(0.005, self.robot_controll_timer_callback)
        
    def main_timer_callback(self):
        self.world.step(render= True)
        time = self.world.current_time
        
        if not self.world.is_simulating():
            self.robot_setup = False
            
        if not self.robot_setup and self.world.is_playing():
            self.get_logger().info('Setting up robot ...')
            
            # Reset ros2 command
            self.robot_command = None
            
            # robot setup
            self.robot_setup = True
            
            self.hanu.set_world_poses(
                # positions= np.tile((0, 0, 1.2), (1, 1)),
                # orientations= np.tile(euler_angles_to_quat((np.radians(-4), 0, 0)), (1,1)))
                positions= np.tile((0, 0, 1), (1, 1)),
                orientations= np.tile((1, 0, 0, 0), (1,1)))
            
            kps = []
            kds = []
            joint_indices = []
            for kp, kd, joint_name in zip(params['rl_kp'], params['rl_kd'], params['joint_names']):
                # if kp == 0:
                #     continue
                kps.append(kp)
                kds.append(kd)
                # kps.append(11459)
                # kds.append(1719)
                joint_indices.append(joint_name)
                
            # print(kps)
            # print(joint_indices)
            # print('\n\n\n\n')
            hanu.set_gains(
                kps= np.tile(kps, (1, 1)),
                kds= np.tile(kds, (1, 1)),
                joint_names= np.array(joint_indices),
            )
            hanu.set_joint_position_targets(positions= np.tile(params['default_dof_pos'], (1, 1)))
            
            max_efforts = np.tile(np.ones(30) * 300, (1, 1))
            self.hanu.set_max_efforts(max_efforts)
            
        else:
            # print(hanu.get_gains())
            pass

        
    def command_callback(self, msg):
        self.robot_command = msg
        
    def robot_controll_timer_callback(self):
        
        if self.robot_command is None:
            self.throttled_log("NO MOTOR COMMAND", msg_type= 'warn')
            return

        self.throttled_log(f'Robot CMD: {self.robot_command.position}', msg_type= 'info')
        positions = np.tile(self.robot_command.position, (1, 1))
        # positions = np.tile(np.ones(30) * -0.7, (1, 1))
        action = ArticulationActions(joint_positions= positions,
                                     joint_names= self.robot_command.name)
        self.hanu.apply_action(action)
        
    def throttled_log(self, msg, tm= 1, msg_type= 'info'):
        current_time = self.get_clock().now().nanoseconds * 1e-9
        if self.prev_time == 0 or current_time - self.prev_time > tm:
            self.prev_time = current_time
            
            if msg_type == 'info':
                self.get_logger().info(msg)
            elif msg_type == 'warn':
                self.get_logger().warning(msg)
            elif msg_type == 'error':
                self.get_logger().error(msg)
        
        




######################################## Inifinite Loop
if __name__ == "__main__":
    rclpy.init(args= None)
    
    isaac_node = IsaacNode(world, hanu)
    rclpy.spin(isaac_node)
    
    isaac_node.destroy_node()
    rclpy.shutdown()

    
    
    
    
    
    
    
    
    # print(f'T:{time:.2f} >>')
    # print(hanu.get_gains())
    # print(hanu.num_dof)
    # print(hanu.joint_names)
    # exit()
    


    
    
        
simulation_app.close()

# Launch app -> isaacsim-python /home/whaly/rl_ws/whaly_isaac_ws/go2_factor_graph.py




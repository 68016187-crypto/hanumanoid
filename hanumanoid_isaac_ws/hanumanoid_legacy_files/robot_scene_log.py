# from isaacsim import SimulationApp
# CONFIG = {"renderer": "RayTracedLighting", "headless": False}
# simulation_app = SimulationApp(CONFIG)

import numpy as np
import yaml
from isaacsim.core.api import World

from isaacsim.core.prims import Articulation
from isaacsim.core.utils.types import ArticulationActions
from omni.isaac.core.utils.rotations import euler_angles_to_quat 

from isaacsim.core.utils import extensions
import omni.usd
from pxr import UsdPhysics

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time


class IsaacNode(Node):
    def __init__(self, 
                 simulation_app,
                 robot_name,
                 base_link_prim,
                 init_pos,
                 usd_path,
                 config_path,
                 publish_clock= False,
                 use_limit_vel= False,
                 ):
        super().__init__('isaac_node')
        
        # ------------------------ IsaacSim Setups ------------------------
        # Enable ROS2 bridge extension
        extensions.enable_extension("isaacsim.ros2.bridge")
        extensions.enable_extension("omni.graph.window.action")
        simulation_app.update()

        # Open .usd scene
        omni.usd.get_context().open_stage(usd_path)
        simulation_app.update()

        # remove imu and joint state publisher
        stage = omni.usd.get_context().get_stage()
        stage.RemovePrim('/Action_Graph/IMU_Publisher')
        stage.RemovePrim('/Action_Graph/Robot_State_Publisher/ros2_publish_joint_state')

        # Get .yaml params
        with open(config_path, "r") as file:
            self._config = yaml.safe_load(file)[robot_name]
            
        # Joint map to Isaac Order
        self._joint_mapping = {}
        for i, joint_name in enumerate(self._config['joint_names']):
            self._joint_mapping.update({joint_name : i})


        
        # ------------------------ World Setups ------------------------
        self._world = World(stage_units_in_meters=1.0)
        self._physics_dt = 0.005
        self._render_dt = 0.005
        self._world.set_simulation_dt(physics_dt= self._physics_dt, 
                                      rendering_dt= self._render_dt)


        
        # ------------------------ Share Variables ------------------------ 
        self._robot_info = {
            'prim': '/' + '/'.join(base_link_prim.split('/')[:-1]),
            'base_link_prim': base_link_prim,
        }
        self._init_pos = init_pos
        self._use_limit_vel = use_limit_vel

        if self._use_limit_vel:
            self.get_logger().info(f"Using joint limit velocity at {self._use_limit_vel} rad/s")


        
        # ------------------------ Stage Setups ------------------------ 
        # Add fixed joint 
        fixed_base_link = UsdPhysics.FixedJoint.Define(stage, '/fixed_link')
        fixed_base_link.CreateBody1Rel().SetTargets([self._robot_info['base_link_prim'] + '/base_link'])
        fixed_base_link.CreateBody0Rel().SetTargets(['/World'])



        # Add robot articulation
        self._robot = Articulation(prim_paths_expr= self._robot_info['base_link_prim'], name= robot_name)

        # Initialize physics
        self._world.reset()
        self._robot.initialize()
        
        # Loop setup
        self._step_count = 0
        self._robot_setup = False
        self.main_timer = self.create_timer(0.005, self.main_timer_callback)
            
        # ros2 setup
        self._robot_command = None
        self._prev_time = 0
        self.command_sub = self.create_subscription(JointState, f'/{robot_name}/ros2_controller/joint_command', self.command_callback, 100)
        self.robot_control_timer = self.create_timer(0.005, self.robot_controll_timer_callback)
        
        
    def main_timer_callback(self):
        # Execute physics step
        self._world.step(render= True)
        time = self._world.current_time
            
        # Check reset
        if not self._world.is_simulating():
            self._robot_setup = False
            
        # Reset robot
        if not self._robot_setup and self._world.is_playing():
            self.get_logger().info('Setting up robot ...')
            
            # Reset ros2 command
            self._robot_command = None
            
            # robot setup
            self._robot_setup = True
            
            if self._init_pos is not None:
                self._robot.set_world_poses(
                    positions= np.tile(self._init_pos['position'], (1, 1)),
                    orientations= np.tile(self._init_pos['orientation'], (1,1)))
            
            kps = []
            kds = []
            joint_indices = []
            for joint_indice, (kp, kd)  in enumerate(zip(self._config['rl_kp'], self._config['rl_kd'])):
                if kp == 0:
                    continue
                kps.append(kp)
                kds.append(kd)
                joint_indices.append(joint_indice)
            # print(kps,kds, joint_indices)
                

            self._robot.set_gains(
                kps= np.tile(kps, (1, 1)),
                kds= np.tile(kds, (1, 1)),
                joint_indices= np.array(joint_indices),
            )
            
            # self._robot.set_max_joint_velocities(np.tile(np.ones(30) * 10, (1, 1)))

            self._robot.set_joint_position_targets(positions= np.tile(self._config['default_dof_pos'], (1, 1)))
            # print(self._config['default_dof_pos'])
            
            # max_efforts = np.tile(np.ones(30) * 300, (1, 1))
            # self.h1.set_max_efforts(max_efforts)

            if (self._use_limit_vel):
                limit_vel = self.rpm_to_rads(6)
                # limit_vel = self.rpm_to_rads(120)
                self._robot.set_max_joint_velocities(np.tile(np.ones(self._config['num_of_dofs']) * limit_vel, (1, 1)))
            
        else:
            # print(f'\n\n----------- {time: .2f} -----------')
            # print(self._robot.get_joints_default_state().positions)
            # print(self._robot.get_gains())
            # print(len(self._robot.dof_names))
            pass

        
    def command_callback(self, msg):
        self._robot_command = msg
        
        
    def robot_controll_timer_callback(self):
        
        if self._robot_command is None:
            self.throttled_log("NO MOTOR COMMAND", msg_type= 'warn')
            return
        
        positions = self._robot_command.position
        self.throttled_log(f'Robot CMD: {positions}', msg_type= 'info')
        
        for i, kp in enumerate(self._config['rl_kp']):
            if kp == 0: positions[i] = 0
        positions = np.tile(positions, (1, 1))   
        
        joint_indices = []
        for joint_name in self._robot_command.name:
            joint_indices.append(self._joint_mapping[joint_name]) 
        
        action = ArticulationActions(joint_positions= positions,
                                     joint_indices= joint_indices)
        self._robot.apply_action(action)
        
        
    def throttled_log(self, msg, tm= 1, msg_type= 'info'):
        current_time = self.get_clock().now().nanoseconds * 1e-9
        if self._prev_time == 0 or current_time - self._prev_time > tm:
            self._prev_time = current_time
            
            if msg_type == 'info':
                self.get_logger().info(msg)
            elif msg_type == 'warn':
                self.get_logger().warning(msg)
            elif msg_type == 'error':
                self.get_logger().error(msg)

    def rpm_to_rads(self, rpm):
        return rpm * np.pi / 30

    def rads_to_rpm(self, rads):
        return rads * 30 / np.pi
        
        

# Launch app -> isaacsim-python /home/whaly/rl_ws/whaly_isaac_ws/go2_factor_graph.py




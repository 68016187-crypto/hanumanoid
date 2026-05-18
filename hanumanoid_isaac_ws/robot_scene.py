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

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time

from copy import deepcopy

ACTUATOR_TYPES = ['EXPLICIT', 'IMPLICIT']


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
                 actuator_type= 'IMPLICIT' # EXPLICIT, IMPLICIT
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

        # Remove default clock publisher if exists
        self._publish_clock = publish_clock
        if self._publish_clock:
            stage = omni.usd.get_context().get_stage()
            prim_path = "/Action_Graph/Robot_State_Publisher/ros2_publish_clock"
            if stage.GetPrimAtPath(prim_path).IsValid():
                stage.RemovePrim(prim_path)

            self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        

        # Set joint state topic name
        self._robot_name = robot_name
        try:
            stage = omni.usd.get_context().get_stage()
            joint_state_prim_path = "/Action_Graph/Robot_State_Publisher/ros2_publish_joint_state"
            joint_state_prim = stage.GetPrimAtPath(joint_state_prim_path)
            if joint_state_prim.IsValid():
                joint_state_prim.GetAttribute("inputs:topicName").Set(f'{self._robot_name}/joint_state')
        except Exception as e:
            self.get_logger().error(f'Failed to set joint state topic name: {e}')

        # Get .yaml params
        with open(config_path, "r") as file:
            self._config = yaml.safe_load(file)[robot_name]


        
        # ------------------------ World Setups ------------------------
        self._world = World(stage_units_in_meters=1.0)
        self._physics_dt = 0.005
        self._render_dt = 0.005
        self._world.set_simulation_dt(physics_dt= self._physics_dt, 
                                      rendering_dt= self._render_dt)


        
        # ------------------------ Share Variables ------------------------ 
        self._robot_info = {
            'prim': '/'.join(base_link_prim.split('/')[:-1]),
            'base_link_prim': base_link_prim,
        }
        self._init_pos = init_pos
        self._use_limit_vel = use_limit_vel
        self._actuator_type = actuator_type if actuator_type in ACTUATOR_TYPES else None
        if self._actuator_type is None:
            self.get_logger().error(f"Actuator Type not found: {actuator_type}")

        self._joint_map = {}
        for joint_name, index in zip(self._config['joint_names'], self._config['joint_mapping']):
            self._joint_map.update({joint_name: index})

        if self._use_limit_vel:
            self.get_logger().info(f"Using joint limit velocity at {self._use_limit_vel} rad/s")
        else:
            self.get_logger().info("Not using LIMIT VELOCITY")


        
        # ------------------------ Stage Setups ------------------------ 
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
        best_effort_qos = QoSProfile(
            reliability= ReliabilityPolicy.BEST_EFFORT,
            history= HistoryPolicy.KEEP_LAST,
            depth= 1
        )
        self._robot_command = None
        self._last_cmd = None
        self._prev_time = 0
        # self.command_sub = self.create_subscription(JointState, f'/{robot_name}/joint_command', self.command_callback, best_effort_qos)
        self.command_sub = self.create_subscription(JointState, f'/{robot_name}/joint_command', self.command_callback, 1)
        self.robot_control_timer = self.create_timer(0.005, self.robot_controll_timer_callback)


        # Joint map to Isaac Order
        # self._joint_mapping = {}
        # # for i, joint_name in enumerate(self._config['joint_names']):
        # for joint_name in self._config['joint_names']:
        #     self._joint_mapping.update({joint_name : self._robot.get_dof_index(joint_name)})

        # Null Joint setups
        try:
            self._null_joints = self._config['unused_joints']
        except:
            self._null_joints = []

        self.prev_joint = np.zeros(len(self._config['joint_names'])).tolist()
        
        
    def main_timer_callback(self):
        # Execute physics step
        self._world.step(render= True)
        # if self._step_count % 4 == 0:
        #     self._world.step(render= True)
        # else:
        #     self._world.step(render= False)
        # self._step_count+= 1
        time = self._world.current_time
        # print(f'{time: .4f}')

        if self._publish_clock:
            clock_msg = Clock()
            t = Time()
            t.sec = int(time)
            t.nanosec = int((time - int(time)) * 1e9)
            clock_msg.clock = t
            self.clock_pub.publish(clock_msg)
            
        # Check reset
        if not self._world.is_simulating():
            self._robot_setup = False
            
        # Reset robot
        if not self._robot_setup and self._world.is_playing():
            self.get_logger().info('Setting up robot ...')
            
            # Reset ros2 command
            self._robot_command = None
            
            
            if self._init_pos is not None:
                self._robot.set_world_poses(
                    positions= np.tile(self._init_pos['position'], (1, 1)),
                    orientations= np.tile(self._init_pos['orientation'], (1,1)))
            
            kps = []
            kds = []
            joint_indices = []
            for joint_name, kp, kd in zip(self._config['joint_names'], self._config['rl_kp'], self._config['rl_kd']):
                if kp == 0:
                    continue
                if self._actuator_type == 'IMPLICIT':
                    kps.append(kp)
                    kds.append(kd)
                else:
                    kps.append(0.0)
                    kds.append(0.0)
                joint_indice = self._robot.get_dof_index(joint_name)
                joint_indices.append(joint_indice)
            # print(kps,kds, joint_indices)
                
                

            self._robot.set_gains(
                kps= np.tile(kps, (1, 1)),
                kds= np.tile(kds, (1, 1)),
                joint_indices= np.array(joint_indices),
            )
            
            # self._robot.set_max_joint_velocities(np.tile(np.ones(30) * 10, (1, 1)))

            # self._robot.set_joint_position_targets(positions= np.tile(self._config['default_dof_pos'], (1, 1)))
            self._robot.set_joint_position_targets(
                positions= np.tile(self._config['default_dof_pos'], (1, 1)),
                joint_indices= np.array(joint_indices)
            )

            self._robot.set_joint_positions(
                positions= np.tile(self._config['default_dof_pos'], (1, 1)),
                joint_indices= np.array(joint_indices)
            )
            # print(self._config['default_dof_pos'])
            
            # max_efforts = np.tile(np.ones(30) * 300, (1, 1))
            # self.h1.set_max_efforts(max_efforts)

            if (self._use_limit_vel):
                limit_vel = self.rpm_to_rads(self._use_limit_vel)
                # limit_vel = self.rpm_to_rads(120)
                self._robot.set_max_joint_velocities(np.tile(np.ones(self._robot.num_dof) * limit_vel, (1, 1)))
            
            # robot setup
            self._robot_setup = True
            
        else:
            # print(f'\n\n----------- {time: .2f} -----------')
            # print(self._robot.get_joints_default_state().positions)
            # print(self._robot.get_gains())
            # print(len(self._robot.dof_names))

            # print('\n\n', self._robot.get_joint_max_velocities())
            pass

        
    def command_callback(self, msg):
        self._robot_command = msg

        if self._robot_command.position != self.prev_joint:
            self.prev_joint = deepcopy(self._robot_command.position)
            time = self.get_clock().now()
            # print('\n\n')
            # print('msg time:', self._robot_command.header.stamp)
            # print('current time:', time)
            # print('\n\n')
        
        
    def robot_controll_timer_callback(self):        
        
        if not self._robot_setup:
            self.throttled_log("World is reset", msg_type='warn')
            self._robot_command = None
        
        if self._robot_command is None:
            self.throttled_log("NO MOTOR COMMAND", msg_type= 'warn')
            return
        
        positions = self._robot_command.position
        
        joint_indices = []
        for joint_name in self._robot_command.name:
            joint_indices.append(self._robot.get_dof_index(joint_name)) 
        
        if self._actuator_type == 'IMPLICIT':
            positions = np.tile(positions, (1, 1))   
            action = ArticulationActions(joint_positions= positions,
                                        joint_indices= joint_indices)
        else:
            target_efforts = []
            current_pos = self._robot.get_joint_positions()[0]
            current_vel = self._robot.get_joint_velocities()[0]
            for joint_index, joint_name, pos in zip(joint_indices, self._robot_command.name, positions):
                if joint_name in self._null_joints:
                    target_efforts.append(0.0)
                else:
                    k_index = self._joint_map[joint_name]
                    target_efforts.append(self._config['rl_kp'][k_index] * (pos - current_pos[joint_index]) - self._config['rl_kd'][k_index] * current_vel[joint_index])

            target_efforts = np.tile(target_efforts, (1, 1))
            action = ArticulationActions(joint_efforts= target_efforts,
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
        
        





# ------------------------ Infinite Loop ------------------------ 
# if __name__ == "__main__":
#     rclpy.init(args= None)
    
#     isaac_node = IsaacNode()
#     rclpy.spin(isaac_node)
    
#     isaac_node.destroy_node()
#     rclpy.shutdown()

 
# simulation_app.close()

# Launch app -> isaacsim-python /home/whaly/rl_ws/whaly_isaac_ws/go2_factor_graph.py




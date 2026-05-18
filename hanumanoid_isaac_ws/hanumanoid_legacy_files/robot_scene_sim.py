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
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time


class IsaacNode(Node):
    def __init__(self, 
                 simulation_app,
                 robot_name,
                 base_link_path,
                 init_pos,
                 usd_path,
                 config_path,
                 publish_clock= False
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
            'prim': f'/World/{robot_name}',
            'base_link_prim': base_link_path,
        }
        self._init_pos = init_pos


        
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
        self._robot_command = None
        self._prev_time = 0
        self.command_sub = self.create_subscription(JointState, f'/{robot_name}/joint_command', self.command_callback, 100)
        self.robot_control_timer = self.create_timer(0.005, self.robot_controll_timer_callback)
        self.odom_pub = self.create_publisher(Odometry, f'/{robot_name}/odom', 10)
        
        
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

        elif self._world.is_playing():
            positions, orientations = self._robot.get_world_poses()
            lin_vels = self._robot.get_linear_velocities()
            ang_vels = self._robot.get_angular_velocities()

            print(positions)
            print(orientations)
            print(lin_vels)
            print(ang_vels)
            print('\n\n')

            robot_odom = Odometry()
            
            robot_odom.header.stamp.sec = int(time)
            robot_odom.header.stamp.nanosec = int((time - int(time)) * 1e9)

            robot_odom.pose.pose.position.x = float(positions[0][0])
            robot_odom.pose.pose.position.y = float(positions[0][1])
            robot_odom.pose.pose.position.z = float(positions[0][2])
            robot_odom.pose.pose.orientation.w = float(orientations[0][0])
            robot_odom.pose.pose.orientation.x = float(orientations[0][1])
            robot_odom.pose.pose.orientation.y = float(orientations[0][2])
            robot_odom.pose.pose.orientation.z = float(orientations[0][3])

            robot_odom.twist.twist.linear.x = float(lin_vels[0][0])
            robot_odom.twist.twist.linear.y = float(lin_vels[0][1])
            robot_odom.twist.twist.linear.z = float(lin_vels[0][2])

            robot_odom.twist.twist.angular.x = float(ang_vels[0][0])
            robot_odom.twist.twist.angular.y = float(ang_vels[0][1])
            robot_odom.twist.twist.angular.z = float(ang_vels[0][2])

            self.odom_pub.publish(robot_odom)
            

        else:
            # print(f'\n\n----------- {time: .2f} -----------')
            # print(self._robot.get_joints_default_state().positions)
            # print(self._robot.get_gains())
            # print(len(self._robot.dof_names))


            # robot_odom = Odometry()
            # robot_odom.pose.pose.position.x = robot_pose[0][0]
            # robot_odom.pose.pose.position.y = robot_pose[0][1]
            # robot_odom.pose.pose.position.z = robot_pose[0][2]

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
        
        





# ------------------------ Infinite Loop ------------------------ 
# if __name__ == "__main__":
#     rclpy.init(args= None)
    
#     isaac_node = IsaacNode()
#     rclpy.spin(isaac_node)
    
#     isaac_node.destroy_node()
#     rclpy.shutdown()

 
# simulation_app.close()

# Launch app -> isaacsim-python /home/whaly/rl_ws/whaly_isaac_ws/go2_factor_graph.py




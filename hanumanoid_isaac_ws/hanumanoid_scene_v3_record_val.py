from isaacsim import SimulationApp
CONFIG = {"renderer": "RayTracedLighting", "headless": False}
simulation_app = SimulationApp(CONFIG)

import omni
from omni.isaac.core.prims import XFormPrim
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim

import rclpy

import argparse
from robot_scene import IsaacNode

from scipy.spatial.transform import Rotation as R
import pandas as pd
import numpy as np
import time
import os
import math


# Argument setups
parser = argparse.ArgumentParser()

parser.add_argument("--use_limit_vel", default= 0, type= int)
parser.add_argument("--save_path", default= r"~/Downloads/recording/", type= str)
parser.add_argument("--file_name", default= 'record_timer_callback')
args = parser.parse_args()




class IsaacNodeWithDataRecord(IsaacNode):
    def __init__(self):
        
        super().__init__(
            simulation_app= simulation_app,
            robot_name= 'hanumanoid',
            base_link_prim= '/World/hanu_a4',
            init_pos= {
                'position': (0, 0, 1),
                'orientation': (1, 0, 0, 0)
            },
            usd_path= r'/home/whaly/hanumanoid_ws/hanumanoid_isaac_ws/hanu_a4_new_plane.usd',
            # config_path= f'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A4_FWrist_v2.yaml',
            # config_path= f'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A4_explicit_new.yaml',
            # config_path= f'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A4_newobs.yaml',
        config_path= f'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A4_newbaseline_for_sim.yaml',
            use_limit_vel= int(args.use_limit_vel)
        )

        self._csv_headers = ['timestep', 'timestamp']
        
        # Task accomplishment
        self._robot_articulation = SingleArticulation(prim_path= self._robot_info['base_link_prim'])
        self._robot_articulation.initialize()
        for i, vel_unit in zip(['base_lin_x', 'base_lin_y', 'base_ang_z'], ['m/s', 'm/s', 'rad/s']):
            self._csv_headers.append(f'{i} ({vel_unit})')
        

        # Gait analysis
        target_prim_path = ['/World/hanu_a4/r_foot_roll_1', '/World/hanu_a4/l_foot_roll_1']
        self._target_prim = []
        for prim_path in target_prim_path:
            prim = SingleRigidPrim(prim_path)
            self._target_prim.append((prim, prim_path.split('/')[-1]))

        self._timestep = 0
        self._recorded_data = []
        self._recorded = False
        self._articulation_setup = False

        for _, name in self._target_prim:
            self._csv_headers.append(f'{name}_z_height')


        # Gait stability
        self.target_joint = ['Joint_r_shoulder_pitch', 'Joint_l_shoulder_pitch']
        for joint_name in self.target_joint:
            self._csv_headers.append(f'{joint_name} (rad)')

        # Body upright
        for i in ['g_x', 'g_y', 'g_z']:
            self._csv_headers.append(i)

        self._recording_timer = self.create_timer(0.005, self._record_timer_callback)


    def _record_timer_callback(self):
        current_time = time.time()
        row = [self._timestep, current_time]

        if not self._world.is_simulating() and not self._recorded:
            self._recorded = True
            # Generate file unique name
            save_path = os.path.expanduser(args.save_path)
            os.makedirs(save_path, exist_ok=True)
            time_str = time.strftime("%Y%m%d_%H%M%S")
            self._csv_file_path = os.path.join(save_path, f"{args.file_name}_{time_str}.csv")

            # Save file
            print(f"Saving recorded data to {self._csv_file_path}...")
            df = pd.DataFrame(self._recorded_data, columns=self._csv_headers)
            df.to_csv(self._csv_file_path, index=False)
            print("Data saved successfully.")

            # Reset values
            self._timestep = 0 
            self._recorded_data = []
            self._articulation_setup = False

            
        elif self._world.is_playing() and self._robot_setup:
            self._recorded = False

            if not self._articulation_setup:
                try:
                    self._robot_articulation.initialize()
                except Exception as e:
                    pass
                self._articulation_setup = True

            if self._robot_articulation is None:
                print('ERROR')
            # Setups
            _, oren = self._robot_articulation.get_world_pose()
            w, x, y, z = oren
            r = R.from_quat([x, y, z, w]).as_matrix()
            r_T = r.T


            # Task accomplishment
            print(self._robot_articulation.get_world_velocity())
            base_vel = self._robot_articulation.get_world_velocity()

            # print(baselink_lin_vel, baselink_ang_vel)
            local_lin_vel = np.matmul(r_T, base_vel[:3])
            local_ang_vel = np.matmul(r_T, base_vel[3:])
            row.append(local_lin_vel[0])
            row.append(local_lin_vel[1])
            row.append(local_ang_vel[2])


            # Gait analysis
            for prim, name in self._target_prim:
                pose, rot = prim.get_world_pose()
                z_height = pose[2]
                row.append(z_height)


            # Gait stability
            for joint_name in self.target_joint:
                joint_pos = self._robot.get_joint_positions()[0][self._robot.get_dof_index(joint_name)]
                row.append(joint_pos)


            # Body uprigth            
            # print(self._robot.get_world_poses())
            gravity_vector = np.matmul(r_T, np.array([0, 0, -1]))
            for v in gravity_vector:
                row.append(v)
            
            
            # Record data
            print(f'DATA [{self._timestep}]>> {row}')
            self._recorded_data.append(row)
            self._timestep += 1

            if self._timestep > 4000:
                self._world.pause()

    # def stepping_function(self, val, threshold= 0.118):
    #     if math.ceil(val * 1000) > threshold * 1000:
    #         return 0
    #     else:
    #         return 1




    # def destroy_node(self):
    #     print(f"Saving recorded data to {self._csv_file_path}...")
    #     df = pd.DataFrame(self._recorded_data, columns=self._csv_headers)
    #     df.to_csv(self._csv_file_path, index=False)
    #     print("Data saved successfully.")
    #     super().destroy_node()




# Main loop
if __name__ == '__main__':
    rclpy.init(args= None)

    isaac_node = IsaacNodeWithDataRecord()
    try:
        rclpy.spin(isaac_node)
    except KeyboardInterrupt:
        pass
    finally:
        isaac_node.destroy_node()
        rclpy.shutdown()

simulation_app.close()
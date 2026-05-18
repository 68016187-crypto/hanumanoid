from isaacsim import SimulationApp
CONFIG = {"renderer": "RayTracedLighting", "headless": False}
simulation_app = SimulationApp(CONFIG)

import rclpy

import argparse
from robot_scene import IsaacNode


# Argument setups
parser = argparse.ArgumentParser()

parser.add_argument("--use_limit_vel", default= 0, type= int)
args = parser.parse_args()




# Main loop
if __name__ == '__main__':
    rclpy.init(args= None)
    
    isaac_node = IsaacNode(
        simulation_app= simulation_app,
        robot_name= 'hanumanoid',
        base_link_prim= '/World/hanu_a4',
        init_pos= {
            'position': (0, 0, 1),
            'orientation': (1, 0, 0, 0)
        },
        # usd_path= r'/home/whaly/hanumanoid_ws/hanumanoid_isaac_ws/hanu_a4_plane.usd',
        usd_path= r'/home/whaly/hanumanoid_ws/hanumanoid_isaac_ws/hanu_a4_new_plane.usd',
        # config_path= r'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A4_FWrist_v2.yaml',
        # config_path= f'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A4_explicit_new.yaml',
        # config_path= f'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A4_delay.yaml',
        # config_path= f'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A4_newobs.yaml',
        config_path= f'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A4_newbaseline_for_sim.yaml',

        use_limit_vel= int(args.use_limit_vel)
    )
    rclpy.spin(isaac_node)
    
    isaac_node.destroy_node()
    rclpy.shutdown()


simulation_app.close()
from isaacsim import SimulationApp
CONFIG = {"renderer": "RayTracedLighting", "headless": False}
simulation_app = SimulationApp(CONFIG)

import rclpy


from robot_scene import IsaacNode

if __name__ == '__main__':
    rclpy.init(args= None)
    
    isaac_node = IsaacNode(
        simulation_app= simulation_app,
        robot_name= 'hanumanoid',
        base_link_prim= '/World/hanu_a3',
        init_pos= {
            'position': (0, 0, 1),
            'orientation': (1, 0, 0, 0)
        },
        usd_path= r'/home/whaly/hanumanoid_ws/hanumanoid_isaac_ws/plane_scene_V3_2.usd',
        config_path= r'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A3_obs.yaml',
        # config_path= r'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A3_484K.yaml',
        # use_limit_vel= 6
    )
    rclpy.spin(isaac_node)
    
    isaac_node.destroy_node()
    rclpy.shutdown()


simulation_app.close()
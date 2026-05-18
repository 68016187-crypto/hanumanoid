from isaacsim import SimulationApp
CONFIG = {"renderer": "RayTracedLighting", "headless": False}
simulation_app = SimulationApp(CONFIG)

import rclpy


from robot_scene import IsaacNode

if __name__ == '__main__':
    rclpy.init(args= None)
    
    isaac_node = IsaacNode(
        simulation_app= simulation_app,
        robot_name= 'h1',
        base_link_prim= '/World/h1',
        init_pos= {
            'position': (0, 0, 1.05),
            'orientation': (1, 0, 0, 0)
        },
        usd_path= r'/home/whaly/hanumanoid_ws/hanumanoid_isaac_ws/h1_plane_scene.usd',
        config_path= r'/home/whaly/hanumanoid_ws/model_params/h1/h1_config.yaml')
        # config_path= r'/home/whaly/hanumanoid_ws/model_params/h1/config_h1_20K.yaml')
    rclpy.spin(isaac_node)
    
    isaac_node.destroy_node()
    rclpy.shutdown()


simulation_app.close()
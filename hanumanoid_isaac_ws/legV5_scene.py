from isaacsim import SimulationApp
CONFIG = {"renderer": "RayTracedLighting", "headless": False}
simulation_app = SimulationApp(CONFIG)

import rclpy


from robot_scene import IsaacNode

if __name__ == '__main__':
    rclpy.init(args= None)
    
    isaac_node = IsaacNode(
        simulation_app= simulation_app,
        robot_name= 'legV5',
        base_link_path= '/World/LegV5_URDF_Export/base_link',
        init_pos= None,
        usd_path= r'/home/whaly/hanumanoid_ws/hanumanoid_isaac_ws/legV5_scene.usd',
        config_path= r'/home/whaly/hanumanoid_ws/model_params/LegV5/config_A0_20K.yaml')
    rclpy.spin(isaac_node)
    
    isaac_node.destroy_node()
    rclpy.shutdown()


simulation_app.close()
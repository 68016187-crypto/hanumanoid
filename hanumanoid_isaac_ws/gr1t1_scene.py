from isaacsim import SimulationApp
CONFIG = {"renderer": "RayTracedLighting", "headless": False}
simulation_app = SimulationApp(CONFIG)

import rclpy


from robot_scene import IsaacNode

if __name__ == '__main__':
    rclpy.init(args= None)
    
    isaac_node = IsaacNode(
        simulation_app= simulation_app,
        robot_name= 'gr1t1',
<<<<<<< HEAD
        base_link_prim= '/World/GR1T1/base',
=======
        base_link_path= '/World/GR1T1/base',
>>>>>>> 6fb4f75c3104f6b855724866e0132146e2624d33
        init_pos= {
            # 'position': (0, 0, 0.93),
            'position': (0, 0, 1),
            'orientation': (1, 0, 0, 0)
        },
        usd_path= r'/home/whaly/hanumanoid_ws/hanumanoid_isaac_ws/gr1t1_scene.usd',
        # config_path= r'/home/whaly/hanumanoid_ws/model_params/gr1t1/config_gr1t1_3K.yaml')
        config_path= r'/home/whaly/hanumanoid_ws/model_params/gr1t1/config_gr1t1_20K.yaml')
    rclpy.spin(isaac_node)
    
    isaac_node.destroy_node()
    rclpy.shutdown()


simulation_app.close()
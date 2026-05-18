from isaacsim import SimulationApp
CONFIG = {"renderer": "RayTracedLighting", "headless": False}
simulation_app = SimulationApp(CONFIG)

import rclpy


from robot_scene_log import IsaacNode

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
        usd_path= r'/home/whaly/hanumanoid_ws/hanumanoid_isaac_ws/hanu_a4_plane.usd',
        config_path= r'/home/whaly/hanumanoid_ws/model_params/hanumanoid/config_A4_50K.yaml',
        use_limit_vel= 6
    )
    import omni.kit.commands

    # graph_path = "/Action_Graph/IMU_Publisher"
    # omni.kit.commands.execute("DeletePrims", paths=[graph_path])
    rclpy.spin(isaac_node)
    
    isaac_node.destroy_node()
    rclpy.shutdown()


simulation_app.close()


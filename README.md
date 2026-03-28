# ROS2-Robot_Control

Commands:

gz sim src/flying_box.sdf

ros2 run vortex_operator_controller_pkg vortex_operator_controller_node

ros2 launch vortex_operator_bridge_pkg vortex_operator_bridge_launch.py

 ros2 action send_goal /vortex_operator/set_pose sfr_coursework2_interface_package/action/DroneControl "{desired_pose: {header: {frame_id: 'world'}, pose: {position: {x: 2.0, y: 2.0, z: 1.0}, orientation: {w: 1.0}}}}"





Robot:

source ~/assessments/coursework2/install/setup.bash
ros2 run vortex_operator_navigation_pkg vortex_operator_navigation_node

ros2 launch nav2_bringup tb4_simulation_launch.py use_simulator:=True headless:=False

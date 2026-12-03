colcon build --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
ros2 launch sim_bringup main_sim.launch.py -d
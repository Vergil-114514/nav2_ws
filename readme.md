cd /home/zhanghangming/nav2_ws
colcon build
source install/setup.bash
ros2 launch dog_nav2_bringup nav2_fastlio_static_map.launch.py map:=/home/zhanghangming/nav2_ws/src/dog_nav2_bringup/maps/scans_new.pcd.yaml

RRT* planner bringup:
cd /home/zhanghangming/nav2_ws
colcon build --packages-select dog_nav2_rrtstar_planner dog_nav2_bringup
source install/setup.bash
ros2 launch dog_nav2_bringup nav2_fastlio_static_map.launch.py map:=/home/zhanghangming/nav2_ws/src/dog_nav2_bringup/maps/scans_new.pcd.yaml

Validation: place a temporary obstacle in the lidar field of view and confirm the route updates in RViz after the obstacle appears on /global_costmap/costmap.

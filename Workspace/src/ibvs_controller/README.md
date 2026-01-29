# IBVS Controller (ROS 2)

Controllore di Image-Based Visual Servoing per robot mobili con camera monoculare.
Calcola `cmd_vel` in base all’errore tra le feature 2D attuali e di riferimento.

## Topics
- `/ibvs/features` (`std_msgs/Float64MultiArray`): [u,v] attuali.
- `/ibvs/features_ref` (`std_msgs/Float64MultiArray`): [u*,v*] target.
- `/camera/camera_info` (`sensor_msgs/CameraInfo`): parametri intrinseci.
- `/ibvs/depth_hint` (`std_msgs/Float64MultiArray`, opzionale): profondità Z.

## Output
- `/cmd_vel` (`geometry_msgs/Twist`): velocità lineari/angolari da applicare al robot.

## Esecuzione
```bash
colcon build --packages-select ibvs_controller
. install/setup.bash
ros2 launch ibvs_controller ibvs_controller.launch.py
```

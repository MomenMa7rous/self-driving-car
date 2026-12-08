# maze_solver (ROS 2, Python)

LSRB maze solver. Subscribes `us/front`, `us/left`, `us/right` (sensor_msgs/Range),
publishes `wheel_setpoint` (std_msgs/Float32MultiArray, `data=[left_pwm, right_pwm]`).

## Build & run
    cd ~/ros2_ws/src && cp -r /path/to/maze_solver .
    cd ~/ros2_ws && colcon build --packages-select maze_solver
    source install/setup.bash
    ros2 launch maze_solver maze_solver.launch.py

## Calibrate (config/maze_solver.yaml)
1. `output_order` / wheel sign: positive PWM must drive that wheel forward.
2. `turn_90_time` at `turn_pwm` until the car spins exactly 90 deg (open loop, no IMU/encoders).
3. `side_wall_threshold`, `front_wall_threshold`, `front_trigger_distance` for your cell width.
4. `junction_approach_time` / `advance_time` so the wheels sit mid-junction and the car clears it.

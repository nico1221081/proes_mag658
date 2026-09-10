# Telemetria completa publicada pelo motor_driver.

std_msgs/Header header
string child_frame_id

# Tempo do ciclo de controlo e idade do ultimo cmd_vel.
float64 dt_s
float64 command_age_s
bool command_timed_out

# Pose estimada por odometria no plano do chao.
float64 x_m
float64 y_m
float64 yaw_rad

# Movimento medido do robo.
float64 measured_linear_velocity_m_s
float64 measured_angular_velocity_rad_s
float64 measured_linear_acceleration_m_s2
float64 measured_angular_acceleration_rad_s2

# Movimento desejado do robo.
float64 target_linear_velocity_m_s
float64 target_angular_velocity_rad_s
float64 target_linear_acceleration_m_s2
float64 target_angular_acceleration_rad_s2

# Dados por roda.
uagv_msgs/WheelTelemetry left_wheel
uagv_msgs/WheelTelemetry right_wheel

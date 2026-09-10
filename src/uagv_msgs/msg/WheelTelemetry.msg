# Telemetria de uma roda do UAGV.

# Ticks absolutos do encoder e ticks desde a ultima amostra.
int64 ticks
int64 delta_ticks

# Velocidade/aceleracao medidas pelo encoder.
float64 measured_angular_velocity_rad_s
float64 measured_linear_velocity_m_s
float64 measured_angular_acceleration_rad_s2
float64 measured_linear_acceleration_m_s2

# Velocidade/aceleracao desejadas pelo comando do robo.
float64 target_angular_velocity_rad_s
float64 target_linear_velocity_m_s
float64 target_angular_acceleration_rad_s2
float64 target_linear_acceleration_m_s2

# Saida do controlador.
float64 pwm_percent
float64 pid_error_rad_s
bool pwm_saturated

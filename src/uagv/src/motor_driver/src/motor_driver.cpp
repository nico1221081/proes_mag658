/**
 * @file motor_driver.cpp
 * @brief Node ROS 2 que controla os motores e calcula odometria do UAGV.
 *
 * Este ficheiro e a parte "ROS/C++" do driver dos motores. Ele nao fala
 * diretamente com os pinos GPIO; para isso chama funcoes em motor_hw.c.
 *
 * Responsabilidades principais:
 *   - receber comandos /cmd_vel;
 *   - converter velocidade linear/angular em targets para cada roda;
 *   - ler ticks dos encoders;
 *   - calcular velocidades, aceleracoes e odometria;
 *   - aplicar PID e enviar PWM para cada motor;
 *   - publicar /odom e /motor/telemetry.
 *
 * Modelo usado:
 *   - x e y sao posicao no plano do chao;
 *   - yaw e a orientacao do robo vista de cima;
 *   - roll/pitch/z nao sao calculados por encoders de rodas.
 */

#include "motor_driver/motor_hw.h"

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "uagv_msgs/msg/motor_telemetry.hpp"

static constexpr double PI = 3.14159265358979323846;


class MotorDriver : public rclcpp::Node {
public:
  // -------------------------------------------------------------------------
  // Constructor
  // -------------------------------------------------------------------------
  /**
   * @brief Cria o node, le parametros, inicializa hardware e arranca o timer.
   *
   * A ordem e importante:
   *   1. declarar e ler parametros ROS;
   *   2. copiar os parametros para as estruturas C de hardware/PID;
   *   3. abrir e reservar GPIO;
   *   4. criar publishers, subscriber e timer.
   */
  MotorDriver() : Node("uagv_motor_driver") {

    // ----- Declare ROS 2 parameters ---------------------------------------
    // Topicos e frames. Estao no YAML para nao ser preciso recompilar quando
    // se muda o nome de um topico ou frame.
    this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    this->declare_parameter<std::string>("odom_topic", "/odom");
    this->declare_parameter<std::string>("motor_telemetry_topic", "/motor/telemetry");
    this->declare_parameter<std::string>("frame_id", "odom");
    this->declare_parameter<std::string>("child_frame_id", "base_link");
    this->declare_parameter<bool>("publish_tf", false);

    // Pinos dos motores.
    this->declare_parameter<int>("left_in1", UAGV_LEFT_IN1);
    this->declare_parameter<int>("left_in2", UAGV_LEFT_IN2);
    this->declare_parameter<int>("left_pwm", UAGV_LEFT_PWM);

    this->declare_parameter<int>("right_in1", UAGV_RIGHT_IN1);
    this->declare_parameter<int>("right_in2", UAGV_RIGHT_IN2);
    this->declare_parameter<int>("right_pwm", UAGV_RIGHT_PWM);

    // Pinos dos encoders.
    this->declare_parameter<int>("left_enc_a", UAGV_LEFT_ENC_A);
    this->declare_parameter<int>("left_enc_b", UAGV_LEFT_ENC_B);
    this->declare_parameter<int>("right_enc_a", UAGV_RIGHT_ENC_A);
    this->declare_parameter<int>("right_enc_b", UAGV_RIGHT_ENC_B);

    // Limites de PWM e parametros geometricos do robo.
    this->declare_parameter<float>("max_pwm", UAGV_DEFAULT_MAX_PWM);
    this->declare_parameter<float>("min_pwm_left", UAGV_DEFAULT_MIN_PWM_LEFT);
    this->declare_parameter<float>("min_pwm_right", UAGV_DEFAULT_MIN_PWM_RIGHT);

    this->declare_parameter<double>("wheel_radius_m", UAGV_WHEEL_RADIUS_M);
    this->declare_parameter<double>("wheel_base_m", UAGV_WHEEL_BASE_M);

    this->declare_parameter<int>("ticks_per_revolution", UAGV_TICKS_PER_REVOLUTION);
    this->declare_parameter<double>("control_hz", UAGV_CONTROL_HZ);
    this->declare_parameter<double>("pwm_freq_hz", UAGV_PWM_FREQ_HZ);

    // Parametros do controlador PID e limites de comando.
    this->declare_parameter<float>("kp", UAGV_DEFAULT_KP);
    this->declare_parameter<float>("ki", UAGV_DEFAULT_KI);
    this->declare_parameter<float>("kd", 0.0);
    this->declare_parameter<int>("left_encoder_sign", 1);
    this->declare_parameter<int>("right_encoder_sign", 1);
    this->declare_parameter<double>("integral_limit", 20.0);
    this->declare_parameter<double>("target_deadband_rad_s", 0.01);
    this->declare_parameter<double>("max_linear_m_s", 0.10);
    this->declare_parameter<double>("max_angular_rad_s", 1.0);
    this->declare_parameter<double>("cmd_timeout_s", 0.5);
    this->declare_parameter<bool>("swap_motors", false);

    // ----- Retrieve parameter values --------------------------------------
    this->get_parameter("cmd_vel_topic", cmd_vel_topic_);
    this->get_parameter("odom_topic", odom_topic_);
    this->get_parameter("motor_telemetry_topic", motor_telemetry_topic_);
    this->get_parameter("frame_id", frame_id_);
    this->get_parameter("child_frame_id", child_frame_id_);
    this->get_parameter("publish_tf", publish_tf_);
    this->get_parameter("left_in1", left_in1_);
    this->get_parameter("left_in2", left_in2_);
    this->get_parameter("left_pwm", left_pwm_);
    this->get_parameter("right_in1", right_in1_);
    this->get_parameter("right_in2", right_in2_);
    this->get_parameter("right_pwm", right_pwm_);
    this->get_parameter("left_enc_a", left_enc_a_);
    this->get_parameter("left_enc_b", left_enc_b_);
    this->get_parameter("right_enc_a", right_enc_a_);
    this->get_parameter("right_enc_b", right_enc_b_);
    this->get_parameter("max_pwm", max_pwm_);
    this->get_parameter("min_pwm_left", min_pwm_left_);
    this->get_parameter("min_pwm_right", min_pwm_right_);
    this->get_parameter("wheel_radius_m", wheel_radius_m_);
    this->get_parameter("wheel_base_m", wheel_base_m_);
    this->get_parameter("ticks_per_revolution", ticks_per_revolution_);
    this->get_parameter("control_hz", control_hz_);
    this->get_parameter("pwm_freq_hz", pwm_freq_hz_);
    this->get_parameter("kp", kp_);
    this->get_parameter("ki", ki_);
    this->get_parameter("kd", kd_);
    this->get_parameter("left_encoder_sign", left_encoder_sign_);
    this->get_parameter("right_encoder_sign", right_encoder_sign_);
    this->get_parameter("integral_limit", integral_limit_);
    this->get_parameter("target_deadband_rad_s", target_deadband_rad_s_);
    this->get_parameter("max_linear_m_s", max_linear_m_s_);
    this->get_parameter("max_angular_rad_s", max_angular_rad_s_);
    this->get_parameter("cmd_timeout_s", cmd_timeout_s_);
    this->get_parameter("swap_motors", swap_motors_);

    // Evita divisao por zero se alguem configurar control_hz <= 0.
    if (control_hz_ <= 0.0) {
      control_hz_ = UAGV_CONTROL_HZ;
    }

    // ----- Configure low-level C structures --------------------------------
    set_up_hardware();
    set_up_pid();

    // ----- Abrir o GPIO e reservar os pinos --------------------------------
    // A partir daqui entramos na parte fisica: abrir GPIO e reservar pinos.
    if (uagv_hardware_open(&hw_) < 0) {
      throw std::runtime_error("Failed to open motor hardware");
    }
    hardware_open_ = true;

    if (uagv_hardware_claim_all(&hw_) < 0) {
      uagv_hardware_close(&hw_);
      hardware_open_ = false;
      throw std::runtime_error("Failed to claim motor hardware");
    }

    // Os ticks atuais sao usados como ponto de partida.
    prev_left_ticks_ = uagv_encoder_ticks(&hw_.left_encoder);
    prev_right_ticks_ = uagv_encoder_ticks(&hw_.right_encoder);
    last_control_time_ = std::chrono::steady_clock::now();
    last_cmd_time_ = last_control_time_;

    // ----- ROS interfaces --------------------------------------------------
    // Publishers da odometria standard e da telemetria completa dos motores.
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
    motor_telemetry_pub_ =
      this->create_publisher<uagv_msgs::msg::MotorTelemetry>(motor_telemetry_topic_, 10);

    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    // Subscriber do comando de velocidade.
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        cmd_vel_topic_, 10, std::bind(&MotorDriver::cmd_vel_callback, this, std::placeholders::_1));

    // Timer principal do controlo. A cada tick chama control_timer_callback().
    auto control_period = std::chrono::duration<double>(1.0 / control_hz_);
    control_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(control_period),
      std::bind(&MotorDriver::control_timer_callback, this)
    );
  }

  // -------------------------------------------------------------------------
  // Destructor
  // -------------------------------------------------------------------------
  /**
   * @brief Fecha o hardware de forma segura.
   *
   * uagv_hardware_close() tambem chama stop_all_motors(), portanto o node tenta
   * deixar os motores parados antes de libertar o GPIO.
   */
  ~MotorDriver()
  {
    // Ao fechar o node, garante que os motores param e o GPIO e libertado.
    if (hardware_open_) {
      uagv_hardware_close(&hw_);
      hardware_open_ = false;
    }
  }

private:

  // -------------------------------------------------------------------------
  // Member variables: ROS parameters
  // -------------------------------------------------------------------------

  std::string cmd_vel_topic_;
  std::string odom_topic_;
  std::string motor_telemetry_topic_;
  std::string frame_id_;
  std::string child_frame_id_;

  bool publish_tf_;

  // -------------------------------------------------------------------------
  // Member variables: hardware parameters
  // -------------------------------------------------------------------------

  int left_in1_;
  int left_in2_;
  int left_pwm_;

  int right_in1_;
  int right_in2_;
  int right_pwm_;

  long prev_left_ticks_ = 0;
  long prev_right_ticks_ = 0;

  int left_enc_a_;
  int left_enc_b_;
  int right_enc_a_;
  int right_enc_b_;

  float kp_;
  float ki_;
  float kd_;

  double wheel_radius_m_;
  double wheel_base_m_;
  double control_hz_;
  double pwm_freq_hz_;
  double integral_limit_;
  double target_deadband_rad_s_;
  double max_linear_m_s_;
  double max_angular_rad_s_;
  double cmd_timeout_s_;

  float max_pwm_;
  float min_pwm_left_;
  float min_pwm_right_;

  int ticks_per_revolution_;
  int left_encoder_sign_;
  int right_encoder_sign_;
  bool swap_motors_;

  // -------------------------------------------------------------------------
  // Variaveis membro: odometria e amostras anteriores
  // -------------------------------------------------------------------------

  // Estado da pose estimada pela odometria.
  double x_m_ = 0.0;
  double y_m_ = 0.0;
  double yaw_rad_ = 0.0;

  // Valores anteriores usados para calcular aceleracoes.
  double prev_measured_left_rad_s_ = 0.0;
  double prev_measured_right_rad_s_ = 0.0;
  double prev_measured_linear_m_s_ = 0.0;
  double prev_measured_angular_rad_s_ = 0.0;

  double prev_target_left_rad_s_ = 0.0;
  double prev_target_right_rad_s_ = 0.0;
  double prev_target_linear_m_s_ = 0.0;
  double prev_target_angular_rad_s_ = 0.0;

  // -------------------------------------------------------------------------
  // Variaveis membro: estado do comando e objetos ROS
  // -------------------------------------------------------------------------

  // Target recebido do /cmd_vel. Usa mutex porque e escrito pelo callback ROS
  // e lido pelo timer de controlo.
  std::mutex target_mutex_;
  double target_linear_m_s_ = 0.0;
  double target_angular_rad_s_ = 0.0;

  UagvHardware hw_;
  UagvPidConfig left_pid_;
  UagvPidConfig right_pid_;
  UagvPidState left_state_ = {};
  UagvPidState right_state_ = {};
  bool hardware_open_ = false;

  std::chrono::steady_clock::time_point last_control_time_;
  std::chrono::steady_clock::time_point last_cmd_time_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<uagv_msgs::msg::MotorTelemetry>::SharedPtr motor_telemetry_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // -------------------------------------------------------------------------
  // Configuracao do hardware e do PID
  // -------------------------------------------------------------------------
  /**
   * @brief Copia os parametros ROS para a estrutura C UagvHardware.
   *
   * motor_hw.c conhece apenas estruturas C. Esta funcao e a ponte entre os
   * parametros ROS lidos no constructor e a configuracao usada pela camada de
   * GPIO/PWM/encoders.
   */
  void set_up_hardware()
  {
    // Comeca com os defaults do C e depois substitui com parametros ROS.
    uagv_hardware_init_defaults(&hw_);

    hw_.left_motor.in1 = left_in1_;
    hw_.left_motor.in2 = left_in2_;
    hw_.left_motor.pwm = left_pwm_;
    hw_.left_motor.min_pwm = min_pwm_left_;

    hw_.right_motor.in1 = right_in1_;
    hw_.right_motor.in2 = right_in2_;
    hw_.right_motor.pwm = right_pwm_;
    hw_.right_motor.min_pwm = min_pwm_right_;

    hw_.left_encoder.gpio_a = left_enc_a_;
    hw_.left_encoder.gpio_b = left_enc_b_;
    hw_.right_encoder.gpio_a = right_enc_a_;
    hw_.right_encoder.gpio_b = right_enc_b_;

    hw_.pwm_freq_hz = pwm_freq_hz_;

    uagv_encoder_set_sign(&hw_.left_encoder, left_encoder_sign_);
    uagv_encoder_set_sign(&hw_.right_encoder, right_encoder_sign_);

    if (swap_motors_) {
      uagv_hardware_swap_motors(&hw_);
    }
  }

  /**
   * @brief Configura os ganhos e limites PID de cada roda.
   *
   * Os ganhos kp/ki/kd sao iguais para esquerda e direita, mas o PWM minimo
   * pode ser diferente porque os motores reais raramente respondem exatamente
   * da mesma forma.
   */
  void set_up_pid()
  {
    // Os dois lados usam os mesmos ganhos, mas podem ter PWM minimo diferente.
    left_pid_.kp = kp_;
    left_pid_.ki = ki_;
    left_pid_.kd = kd_;
    left_pid_.max_pwm = max_pwm_;
    left_pid_.min_pwm = min_pwm_left_;
    left_pid_.integral_limit = integral_limit_;
    left_pid_.target_deadband_rad_s = target_deadband_rad_s_;

    right_pid_ = left_pid_;
    right_pid_.min_pwm = min_pwm_right_;
  }

  // -------------------------------------------------------------------------
  // ROS callbacks
  // -------------------------------------------------------------------------
  /**
   * @brief Callback do /cmd_vel.
   *
   * Recebe velocidade linear e angular desejadas, limita aos valores seguros e
   * guarda o instante de chegada. O timer de controlo usa esse instante para
   * parar o robo se o comando ficar velho demais.
   */
  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg) 
  {
    // Guarda o comando mais recente e limita-o aos valores seguros do YAML.
    std::lock_guard<std::mutex> lock(target_mutex_);
    target_linear_m_s_ = uagv_clamp(msg->linear.x, -max_linear_m_s_, max_linear_m_s_);
    target_angular_rad_s_ = uagv_clamp(msg->angular.z, -max_angular_rad_s_, max_angular_rad_s_);
    last_cmd_time_ = std::chrono::steady_clock::now();
  }

  /**
   * @brief Callback chamado periodicamente pelo timer de controlo.
   *
   * Copia o comando atual de forma protegida por mutex, verifica timeout, e
   * chama control_step() para fazer a leitura dos encoders, PID, odometria e
   * publicacao.
   */
  void control_timer_callback()
  {
    // Copia o comando para variaveis locais. Assim o mutex fica bloqueado
    // durante muito pouco tempo.
    double target_linear_m_s;
    double target_angular_rad_s;
    double command_age_s;

    auto now = std::chrono::steady_clock::now();

    {
      std::lock_guard<std::mutex> lock(target_mutex_);
      target_linear_m_s = target_linear_m_s_;
      target_angular_rad_s = target_angular_rad_s_;
      command_age_s = std::chrono::duration<double>(now - last_cmd_time_).count();
    }

    if (command_age_s < 0.0) {
      command_age_s = 0.0;
    }

    // Se o comando for velho demais, para o robo por seguranca.
    bool command_timed_out = cmd_timeout_s_ > 0.0 && command_age_s > cmd_timeout_s_;
    if (command_timed_out) {
      target_linear_m_s = 0.0;
      target_angular_rad_s = 0.0;
    }

    control_step(target_linear_m_s, target_angular_rad_s, command_age_s, command_timed_out);
  }

  // -------------------------------------------------------------------------
  // Small math/message helpers
  // -------------------------------------------------------------------------
  /**
   * @brief Normaliza yaw para o intervalo [-pi, pi].
   */
  double normalize_yaw(double yaw_rad)
  {
    // Mantem yaw dentro de [-pi, pi], que e mais facil de ler e publicar.
    while (yaw_rad > PI) yaw_rad -= 2.0 * PI;
    while (yaw_rad < -PI) yaw_rad += 2.0 * PI;
    return yaw_rad;
  }

  /**
   * @brief Preenche a telemetria de uma roda.
   *
   * @param msg Mensagem da roda a preencher.
   * @param ticks Ticks absolutos do encoder.
   * @param delta_ticks Ticks desde o ultimo ciclo.
   * @param measured_rad_s Velocidade medida da roda.
   * @param prev_measured_rad_s Velocidade medida no ciclo anterior.
   * @param target_rad_s Velocidade alvo da roda.
   * @param prev_target_rad_s Velocidade alvo no ciclo anterior.
   * @param pwm_percent PWM calculado pelo PID.
   * @param dt Tempo do ciclo de controlo.
   */
  void fill_wheel_msg(
    uagv_msgs::msg::WheelTelemetry &msg,
    long ticks,
    long delta_ticks,
    double measured_rad_s,
    double prev_measured_rad_s,
    double target_rad_s,
    double prev_target_rad_s,
    double pwm_percent,
    double dt
  )
  {
    // Preenche a parte da mensagem que pertence a uma roda.
    msg.ticks = ticks;
    msg.delta_ticks = delta_ticks;

    msg.measured_angular_velocity_rad_s = measured_rad_s;
    msg.measured_linear_velocity_m_s = measured_rad_s * wheel_radius_m_;
    msg.measured_angular_acceleration_rad_s2 = (measured_rad_s - prev_measured_rad_s) / dt;
    msg.measured_linear_acceleration_m_s2 =
      msg.measured_angular_acceleration_rad_s2 * wheel_radius_m_;

    msg.target_angular_velocity_rad_s = target_rad_s;
    msg.target_linear_velocity_m_s = target_rad_s * wheel_radius_m_;
    msg.target_angular_acceleration_rad_s2 = (target_rad_s - prev_target_rad_s) / dt;
    msg.target_linear_acceleration_m_s2 =
      msg.target_angular_acceleration_rad_s2 * wheel_radius_m_;

    msg.pwm_percent = pwm_percent;
    msg.pid_error_rad_s = target_rad_s - measured_rad_s;
    msg.pwm_saturated = std::fabs(pwm_percent) >= max_pwm_ - 0.001;
  }

  // -------------------------------------------------------------------------
  // Publishers
  // -------------------------------------------------------------------------
  /**
   * @brief Publica nav_msgs/Odometry e, opcionalmente, TF odom -> base_link.
   */
  void publish_odom(
    const rclcpp::Time &stamp,
    double measured_linear_m_s,
    double measured_angular_rad_s
  )
  {
    // /odom e a mensagem standard que RViz/Nav2 sabem interpretar.
    nav_msgs::msg::Odometry msg;

    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id_;
    msg.child_frame_id = child_frame_id_;

    msg.pose.pose.position.x = x_m_;
    msg.pose.pose.position.y = y_m_;
    msg.pose.pose.position.z = 0.0;
    msg.pose.pose.orientation.x = 0.0;
    msg.pose.pose.orientation.y = 0.0;
    msg.pose.pose.orientation.z = std::sin(yaw_rad_ / 2.0);
    msg.pose.pose.orientation.w = std::cos(yaw_rad_ / 2.0);

    msg.twist.twist.linear.x = measured_linear_m_s;
    msg.twist.twist.angular.z = measured_angular_rad_s;

    odom_pub_->publish(msg);

    if (!publish_tf_ || !tf_broadcaster_) {
      return;
    }

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header = msg.header;
    tf_msg.child_frame_id = child_frame_id_;
    tf_msg.transform.translation.x = x_m_;
    tf_msg.transform.translation.y = y_m_;
    tf_msg.transform.translation.z = 0.0;
    tf_msg.transform.rotation = msg.pose.pose.orientation;

    tf_broadcaster_->sendTransform(tf_msg);
  }

  /**
   * @brief Publica a mensagem custom com todos os detalhes do motor.
   */
  void publish_motor_telemetry(
    const rclcpp::Time &stamp,
    double dt,
    double command_age_s,
    bool command_timed_out,
    long left_ticks,
    long right_ticks,
    long delta_left_ticks,
    long delta_right_ticks,
    double measured_left_rad_s,
    double measured_right_rad_s,
    double measured_linear_m_s,
    double measured_angular_rad_s,
    double target_left_rad_s,
    double target_right_rad_s,
    double target_linear_m_s,
    double target_angular_rad_s,
    double left_pwm_percent,
    double right_pwm_percent
  )
  {
    // /motor/telemetry guarda informacao extra para debug e afinacao do PID.
    uagv_msgs::msg::MotorTelemetry msg;

    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id_;
    msg.child_frame_id = child_frame_id_;

    msg.dt_s = dt;
    msg.command_age_s = command_age_s;
    msg.command_timed_out = command_timed_out;

    msg.x_m = x_m_;
    msg.y_m = y_m_;
    msg.yaw_rad = yaw_rad_;

    msg.measured_linear_velocity_m_s = measured_linear_m_s;
    msg.measured_angular_velocity_rad_s = measured_angular_rad_s;
    msg.measured_linear_acceleration_m_s2 =
      (measured_linear_m_s - prev_measured_linear_m_s_) / dt;
    msg.measured_angular_acceleration_rad_s2 =
      (measured_angular_rad_s - prev_measured_angular_rad_s_) / dt;

    msg.target_linear_velocity_m_s = target_linear_m_s;
    msg.target_angular_velocity_rad_s = target_angular_rad_s;
    msg.target_linear_acceleration_m_s2 =
      (target_linear_m_s - prev_target_linear_m_s_) / dt;
    msg.target_angular_acceleration_rad_s2 =
      (target_angular_rad_s - prev_target_angular_rad_s_) / dt;

    fill_wheel_msg(
      msg.left_wheel,
      left_ticks,
      delta_left_ticks,
      measured_left_rad_s,
      prev_measured_left_rad_s_,
      target_left_rad_s,
      prev_target_left_rad_s_,
      left_pwm_percent,
      dt
    );
    fill_wheel_msg(
      msg.right_wheel,
      right_ticks,
      delta_right_ticks,
      measured_right_rad_s,
      prev_measured_right_rad_s_,
      target_right_rad_s,
      prev_target_right_rad_s_,
      right_pwm_percent,
      dt
    );

    motor_telemetry_pub_->publish(msg);
  }

  // -------------------------------------------------------------------------
  // Control loop
  // -------------------------------------------------------------------------
  /**
   * @brief Executa um ciclo completo de controlo.
   *
   * Um ciclo faz:
   *   1. calcular dt real;
   *   2. ler ticks dos encoders;
   *   3. calcular velocidades medidas;
   *   4. calcular targets das rodas;
   *   5. executar PID;
   *   6. integrar odometria;
   *   7. enviar PWM;
   *   8. publicar /odom e /motor/telemetry.
   */
  void control_step(
    double target_linear_m_s,
    double target_angular_rad_s,
    double command_age_s,
    bool command_timed_out
  )
  {
    // dt e o tempo real desde o ultimo ciclo. Usar dt real evita assumir que
    // o timer corre sempre exatamente a 50 Hz.
    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last_control_time_).count();
    last_control_time_ = now;

    if (dt <= 0.0) {
      dt = 1.0 / control_hz_;
    }

    // Ticks absolutos dos encoders.
    long left_ticks = uagv_encoder_ticks(&hw_.left_encoder);
    long right_ticks = uagv_encoder_ticks(&hw_.right_encoder);

    // Deltas desde a amostra anterior. E daqui que sai a velocidade.
    long delta_left_ticks = left_ticks - prev_left_ticks_;
    long delta_right_ticks = right_ticks - prev_right_ticks_;

    prev_left_ticks_ = left_ticks;
    prev_right_ticks_ = right_ticks;

    // Velocidade medida de cada roda em rad/s.
    double measured_left_rad_s =
      uagv_ticks_to_rad_s(delta_left_ticks, dt, ticks_per_revolution_);
    double measured_right_rad_s =
      uagv_ticks_to_rad_s(delta_right_ticks, dt, ticks_per_revolution_);

    // Modelo diferencial do robo.
    double measured_linear_m_s =
      wheel_radius_m_ * (measured_right_rad_s + measured_left_rad_s) / 2.0;
    double measured_angular_rad_s =
      wheel_radius_m_ * (measured_right_rad_s - measured_left_rad_s) / wheel_base_m_;

    // Targets das rodas calculados a partir do comando linear/angular.
    double target_left_rad_s = uagv_wheel_target_rad_s(
      target_linear_m_s,
      target_angular_rad_s,
      wheel_base_m_,
      wheel_radius_m_,
      UAGV_WHEEL_LEFT
    );
    double target_right_rad_s = uagv_wheel_target_rad_s(
      target_linear_m_s,
      target_angular_rad_s,
      wheel_base_m_,
      wheel_radius_m_,
      UAGV_WHEEL_RIGHT
    );

    // PID: compara target com medida e devolve PWM.
    double left_pwm_percent = uagv_pid_step(
      &left_pid_,
      &left_state_,
      target_left_rad_s,
      measured_left_rad_s,
      dt
    );
    double right_pwm_percent = uagv_pid_step(
      &right_pid_,
      &right_state_,
      target_right_rad_s,
      measured_right_rad_s,
      dt
    );

    // Integracao da pose. Usa o heading medio para melhorar curvas.
    double delta_yaw = measured_angular_rad_s * dt;
    double middle_yaw = yaw_rad_ + delta_yaw / 2.0;
    x_m_ += measured_linear_m_s * std::cos(middle_yaw) * dt;
    y_m_ += measured_linear_m_s * std::sin(middle_yaw) * dt;
    yaw_rad_ = normalize_yaw(yaw_rad_ + delta_yaw);

    // Envia PWM final para o hardware.
    uagv_set_motor_pwm(&hw_, &hw_.left_motor, left_pwm_percent);
    uagv_set_motor_pwm(&hw_, &hw_.right_motor, right_pwm_percent);

    // Publica odometria e telemetria com o mesmo timestamp.
    rclcpp::Time stamp = this->now();
    publish_odom(stamp, measured_linear_m_s, measured_angular_rad_s);
    publish_motor_telemetry(
      stamp,
      dt,
      command_age_s,
      command_timed_out,
      left_ticks,
      right_ticks,
      delta_left_ticks,
      delta_right_ticks,
      measured_left_rad_s,
      measured_right_rad_s,
      measured_linear_m_s,
      measured_angular_rad_s,
      target_left_rad_s,
      target_right_rad_s,
      target_linear_m_s,
      target_angular_rad_s,
      left_pwm_percent,
      right_pwm_percent
    );

    prev_measured_left_rad_s_ = measured_left_rad_s;
    prev_measured_right_rad_s_ = measured_right_rad_s;
    prev_measured_linear_m_s_ = measured_linear_m_s;
    prev_measured_angular_rad_s_ = measured_angular_rad_s;

    prev_target_left_rad_s_ = target_left_rad_s;
    prev_target_right_rad_s_ = target_right_rad_s;
    prev_target_linear_m_s_ = target_linear_m_s;
    prev_target_angular_rad_s_ = target_angular_rad_s;
  }

};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MotorDriver>());
  rclcpp::shutdown();
  return 0;
}

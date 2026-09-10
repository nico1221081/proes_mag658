/**
 * @file mag658_coms_analysis.cpp
 * @brief Driver MAG658 com diagnostico extra para analisar perdas e frequencia.
 *
 * Este ficheiro e parecido com mag658_node.cpp, mas acrescenta contadores de
 * comunicacao. Ele foi feito para testar a estabilidade do sensor quando se
 * muda o intervalo entre scans, por exemplo 1000 ms, 500 ms, 100 ms, 50 ms.
 *
 * O node publica:
 *   - /mag658/data: dados convertidos do sensor;
 *   - /mag658/comm_diagnostics: estatisticas de comunicacao.
 *
 * Os diagnosticos ajudam a responder perguntas como:
 *   - quantos frames chegaram;
 *   - quantos falharam checksum;
 *   - quantos pacotes foram perdidos, duplicados ou fora de ordem;
 *   - qual foi o intervalo medio/maximo entre amostras.
 *
 * Mantem a mesma arquitetura por threads:
 *   - read_loop(): recebe bytes e cria pacotes;
 *   - processing_loop(): valida, interpreta e publica.
 *
 * Nota: este executavel e o mag658_node registam-se com o mesmo nome de node
 * (mag658_node) e usam a mesma porta serie, por isso nunca podem correr ao
 * mesmo tempo. Em funcionamento normal usa-se o mag658_node; este so entra
 * em cena para as campanhas de caracterizacao.
 */

#include <cstdint>
#include <mag658_msgs/msg/comm_diagnostics.hpp>
#include <mag658_msgs/msg/mag_data.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <string>
#include <thread>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cmath>
#include <iomanip>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <limits>
#include <mutex>
#include <vector>
#include <functional>

class Mag658Node : public rclcpp::Node {
public:
  // Constructor: prepara parametros, publishers, servico, timer e threads.
  Mag658Node() : Node("mag658_node") {
    // Parametros lidos do YAML ou da linha de comandos.
    this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
    this->declare_parameter<int>("baudrate", 115200);

    this->declare_parameter<std::string>("frame_id", "mag658");
    this->declare_parameter<bool>("auto_start", false);

    this->declare_parameter<int>("scan_data_type", 3);
    this->declare_parameter<int>("scan_average_count", 1);
    this->declare_parameter<int>("scan_repeat_count", 0xFFFFFF);
    this->declare_parameter<int>("scan_time_delay", 100);
    this->declare_parameter<int>("scan_start_delay", 100);
    this->declare_parameter<int>("startup_delay_ms", 0);

    std::string port = this->get_parameter("port").as_string();
    int baudrate = this->get_parameter("baudrate").as_int();

    frame_id_ = this->get_parameter("frame_id").as_string();
    auto_start_ = this->get_parameter("auto_start").as_bool();

    scan_data_type_ = this->get_parameter("scan_data_type").as_int();

    if (scan_data_type_ < 1 || scan_data_type_ > 3) {
      RCLCPP_WARN(this->get_logger(),
                  "Invalid scan_data_type %d. Using default value 3.",
                  scan_data_type_);
      scan_data_type_ = 3;
    }

    scan_average_count_ = get_u24_parameter("scan_average_count", 1, 1);
    scan_repeat_count_ = get_u24_parameter("scan_repeat_count", 0xFFFFFF, 1);
    scan_time_delay_ = get_u24_parameter("scan_time_delay", 100, 0);
    scan_start_delay_ = get_u24_parameter("scan_start_delay", 100, 0);

    int startup_delay_ms = this->get_parameter("startup_delay_ms").as_int();

    if (startup_delay_ms < 0) {
      RCLCPP_WARN(this->get_logger(),
                  "Invalid startup_delay_ms %d. Using 0.",
                  startup_delay_ms);
      startup_delay_ms = 0;
    }

    // Publisher dos dados reais do sensor.
    publisher_ = this->create_publisher<mag658_msgs::msg::MagData>(
        "mag658/data", rclcpp::SensorDataQoS());

    // Publisher dos contadores usados nos testes de comunicacao.
    diagnostics_publisher_ =
        this->create_publisher<mag658_msgs::msg::CommDiagnostics>(
            "mag658/comm_diagnostics", 10);

    streaming_service_ = this->create_service<std_srvs::srv::SetBool>(
    "mag658/set_streaming",
    std::bind(&Mag658Node::set_streaming_callback, this, std::placeholders::_1, std::placeholders::_2));

    // Timer que imprime/publica diagnosticos de forma periodica.
    diagnostics_timer_ = this->create_wall_timer(
        std::chrono::seconds(5),
        std::bind(&Mag658Node::print_diagnostics, this));

    // Abertura da porta serie depois dos parametros estarem validados.
    if (!open_serial_port(port, baudrate)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open serial port %s",
                   port.c_str());
      return;
    }

    RCLCPP_INFO(this->get_logger(), "Opened serial port %s at %d baud",
                port.c_str(), baudrate);

    if (startup_delay_ms > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(startup_delay_ms));
    }

    // Thread consumidora: processa pacotes completos.
    processing_thread_ = std::thread(&Mag658Node::processing_loop, this);

    // Thread produtora: le bytes da porta serie.
    read_thread_ = std::thread(&Mag658Node::read_loop, this);

    // Descobre o endereco do sensor antes de pedir scans.
    if(!req_serialno()){
      RCLCPP_ERROR(this->get_logger(), "Failed to send serial number request");
    }
  }

  ~Mag658Node() {
    uint8_t addr = sensor_address_.load();

    if (serial_fd_ >= 0 && addr != 0) {
      req_cancel_op();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    running_.store(false);
    queue_cv_.notify_all();

    if (read_thread_.joinable()) {
      read_thread_.join();
    }

    if (processing_thread_.joinable()) {
      processing_thread_.join();
    }

    if (serial_fd_ >= 0) {
      close(serial_fd_);
      serial_fd_ = -1;
    }
  }

private:
  int serial_fd_ = -1;                     // File descriptor da porta serie.
  std::atomic<uint8_t> sensor_address_{0}; // Endereco descoberto no REP_SERIALNO.
  uint16_t serial_number_ = 0;             // Numero de serie do sensor.
  std::array<uint8_t, 16> sensor_id_{};    // ID unico do sensor.
  std::atomic<bool> running_{true};        // False quando o node esta a fechar.

  std::thread read_thread_;                // Le bytes da porta serie.
  std::thread processing_thread_;          // Processa pacotes ja montados.

  std::mutex serial_write_mutex_;          // Protege escrita concorrente na porta serie.

  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr streaming_service_;

  std::atomic<bool> streaming_enabled_{false}; // Estado atual da aquisicao.

  std::string frame_id_{"mag658"};         // Header frame_id de MagData.
  bool auto_start_{false};                 // Se true, comeca scans automaticamente.

  int scan_data_type_{3};                  // 1=mag, 2=accel, 3=ambos.
  uint32_t scan_average_count_{1};         // Medias internas por leitura.
  uint32_t scan_repeat_count_{0xFFFFFF};   // 0xFFFFFF = continuo.
  uint32_t scan_time_delay_{100};          // Intervalo entre scans, em ms.
  uint32_t scan_start_delay_{100};         // Atraso inicial, em ms.

  // Payload bruto com timestamp de chegada.
  struct RawPacket {
    std::vector<uint8_t> payload;
    rclcpp::Time timeStamp;
  };

  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<RawPacket> packet_queue_;

  static constexpr size_t MAX_QUEUE_SIZE = 1000;
  std::atomic<uint64_t> dropped_raw_packets_{0};

  // ---------------- Communication diagnostics ----------------
  // Estes contadores sao atomicos porque podem ser atualizados/lidos por
  // threads diferentes.

  std::atomic<uint64_t> serial_read_calls_{0};
  std::atomic<uint64_t> serial_read_errors_{0};
  std::atomic<uint64_t> serial_timeouts_{0};
  std::atomic<uint64_t> bytes_received_{0};

  std::atomic<uint64_t> frames_detected_{0};
  std::atomic<uint64_t> frames_too_long_{0};
  std::atomic<uint64_t> framing_errors_{0};

  std::atomic<uint64_t> raw_packets_queued_{0};
  std::atomic<uint64_t> max_queue_depth_{0};

  std::atomic<uint64_t> packets_processed_{0};
  std::atomic<uint64_t> packets_too_short_{0};
  std::atomic<uint64_t> checksum_errors_{0};
  std::atomic<uint64_t> unknown_commands_{0};

  std::atomic<uint64_t> autoscan_packets_{0};
  std::atomic<uint64_t> published_packets_{0};

  std::atomic<uint64_t> lost_packets_{0};
  std::atomic<uint64_t> duplicate_packets_{0};
  std::atomic<uint64_t> out_of_order_packets_{0};

  std::atomic<uint64_t> invalid_mag_packets_{0};
  std::atomic<uint64_t> invalid_accel_packets_{0};
  std::atomic<uint64_t> invalid_temp_packets_{0};

  // Protege o estado de diagnostico que nao e atomico, escrito pela
  // processing_loop() e lido pela callback do timer do ROS.
  std::mutex diagnostics_mutex_;

  uint32_t last_packet_number_{0};
  bool has_last_packet_number_{false};

  rclcpp::Time first_autoscan_time_;
  rclcpp::Time last_autoscan_time_;
  rclcpp::Time previous_autoscan_time_;
  bool has_first_autoscan_time_{false};
  bool has_previous_autoscan_time_{false};

  double dt_sum_s_{0.0};
  double dt_sq_sum_s_{0.0};
  double max_gap_s_{0.0};
  uint64_t dt_samples_{0};

  rclcpp::TimerBase::SharedPtr diagnostics_timer_;

  rclcpp::Publisher<mag658_msgs::msg::MagData>::SharedPtr publisher_;
  rclcpp::Publisher<mag658_msgs::msg::CommDiagnostics>::SharedPtr
      diagnostics_publisher_;

  // Servico /mag658/set_streaming: liga ou para a aquisicao.
  void set_streaming_callback(
      const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
      std::shared_ptr<std_srvs::srv::SetBool::Response> response) {

    if (serial_fd_ < 0) {
      response->success = false;
      response->message = "Serial port is not open.";
      return;
    }

    uint8_t addr = sensor_address_.load();

    if (addr == 0) {
      response->success = false;
      response->message =
          "Sensor address is still unknown. Wait for REP_SERIALNO.";
      return;
    }

    if (request->data) {
      if (streaming_enabled_.load()) {
        response->success = true;
        response->message = "Streaming is already active.";
        return;
      }

      reset_acquisition_diagnostics();

      if (!req_scan_auto_res()) {
        response->success = false;
        response->message = "Failed to send auto-scan request.";
        return;
      }

      streaming_enabled_.store(true);

      response->success = true;
      response->message = "Streaming started.";
      RCLCPP_INFO(this->get_logger(), "Streaming started by service call.");
    } else {
      if (!streaming_enabled_.load()) {
        response->success = true;
        response->message = "Streaming is already stopped.";
        return;
      }

      if (!req_cancel_op()) {
        response->success = false;
        response->message = "Failed to send cancel operation request.";
        return;
      }

      streaming_enabled_.store(false);

      response->success = true;
      response->message = "Streaming stopped.";
      RCLCPP_INFO(this->get_logger(), "Streaming stopped by service call.");
    }
  }

  // Configura UART em modo raw, 8N1, sem flow control.
  bool open_serial_port(const std::string &port, int baudrate) {
    serial_fd_ = open(port.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
    if (serial_fd_ < 0) {
      return false;
    }

    struct termios tty;
    if (tcgetattr(serial_fd_, &tty) != 0) {
      close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }

    cfmakeraw(&tty);

    speed_t speed = B115200;
    switch (baudrate) {
    case 9600:
      speed = B9600;
      break;
    case 19200:
      speed = B19200;
      break;
    case 38400:
      speed = B38400;
      break;
    case 57600:
      speed = B57600;
      break;
    case 115200:
      speed = B115200;
      break;
    default:
      RCLCPP_WARN(this->get_logger(), "Unsupported baudrate %d, using 115200",
                  baudrate);
      speed = B115200;
      break;
    }

    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 1; // 0.1 s timeout

    tcflush(serial_fd_, TCIOFLUSH);

    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
      close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }

    return true;
  }

  // Acrescenta checksum e enquadramento DLE/STX-DLE/ETX antes de escrever.
  bool send_payload(const std::vector<uint8_t> &payload) {
    std::vector<uint8_t> body = payload;
    std::vector<uint8_t> checksum_bytes = checksum(body);

    body.push_back(checksum_bytes[0]);
    body.push_back(checksum_bytes[1]);

    std::vector<uint8_t> frame;
    frame.push_back(0x10);
    frame.push_back(0x02);

    for (uint8_t b : body) {
      frame.push_back(b);
      if (b == 0x10) {
        frame.push_back(0x10);
      }
    }

    frame.push_back(0x10);
    frame.push_back(0x03);

    {
      std::lock_guard<std::mutex> lock(serial_write_mutex_);

      if (serial_fd_ < 0) {
        RCLCPP_ERROR(this->get_logger(), "Cannot write: serial port is closed");
        return false;
      }

      size_t total_written = 0;
      while (total_written < frame.size()) {
        ssize_t written = write(serial_fd_, frame.data() + total_written,
                                frame.size() - total_written);

        if (written < 0) {
          RCLCPP_ERROR(this->get_logger(), "Failed to write to serial port");
          return false;
        }

        if (written == 0) {
          RCLCPP_ERROR(this->get_logger(), "Serial port wrote 0 bytes");
          return false;
        }

        total_written += static_cast<size_t>(written);
      }
    }

    return true;
  }

  bool req_serialno() {
    std::vector<uint8_t> payload;
    payload.push_back(0xFF);
    payload.push_back(0x0E);

    if (!send_payload(payload)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to send serial number request");
      return false;
    }
    RCLCPP_INFO(this->get_logger(), "Sent serial number request.");
    return true;
  }


  uint32_t get_u24_parameter(const std::string &name, uint32_t default_value, uint32_t min_value) {
    int64_t value = this->get_parameter(name).as_int();

    if (value < static_cast<int64_t>(min_value)) {
      RCLCPP_WARN(this->get_logger(),
                  "Parameter %s has invalid value %ld. Minimum allowed is %u. Using default value %u.",
                  name.c_str(),
                  static_cast<long>(value),
                  min_value,
                  default_value);

      return default_value;
    }

    if (value > 0xFFFFFF) {
      RCLCPP_WARN(this->get_logger(),
                  "Parameter %s has value %ld, which exceeds the 24-bit limit. Using maximum value 0xFFFFFF.",
                  name.c_str(),
                  static_cast<long>(value));

      return 0xFFFFFF;
    }

    return static_cast<uint32_t>(value);
  }

  // Recebe um número de 32 bits e escreve os 3 bytes menos significativos em
  // buf
  // Serve para montar campos do protocolo do sensor, que usa números em 3
  // bytes.
  void int_to_3_bytes(uint32_t val, std::vector<uint8_t> &buf) {
    buf.push_back(val & 0xFF);
    buf.push_back((val >> 8) & 0xFF);
    buf.push_back((val >> 16) & 0xFF);
  }

  bool req_scan_auto_res() {
    uint8_t addr = sensor_address_.load();

    if (addr == 0) {
      RCLCPP_ERROR(this->get_logger(),
                   "Cannot start autoscan: unknown sensor address");
      return false;
    }

    uint8_t dat_type = static_cast<uint8_t>(scan_data_type_);
    uint32_t avrg_cnt = scan_average_count_;
    uint32_t repeat_cnt = scan_repeat_count_;
    uint32_t time_del = scan_time_delay_;
    uint32_t start_del = scan_start_delay_;

    std::vector<uint8_t> payload;

    payload.push_back(addr);
    payload.push_back(0x04);
    payload.push_back(dat_type);
    int_to_3_bytes(avrg_cnt, payload);
    int_to_3_bytes(repeat_cnt, payload);
    int_to_3_bytes(time_del, payload);
    int_to_3_bytes(start_del, payload);

    if (!send_payload(payload)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to send auto-scan request");
      return false;
    }
    RCLCPP_INFO(this->get_logger(), "Sent auto-scan request.");
    return true;
  }
  bool req_cancel_op() {
    uint8_t addr = sensor_address_.load();

    if (addr == 0) {
      RCLCPP_ERROR(this->get_logger(),
                   "Cannot cancel operation: unknown sensor address");
      return false;
    }

    std::vector<uint8_t> payload;
    payload.push_back(addr);
    payload.push_back(0x00); // REQ_CANCEL_OP
    payload.push_back(0x00); // CANCEL_CONDITION reservado

    if (!send_payload(payload)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to send cancel operation request");
      return false;
    }
    RCLCPP_INFO(this->get_logger(), "Sent cancel operation request.");
    return true;
  }

  enum class RxState { WAIT_DLE, WAIT_STX, IN_FRAME, AFTER_DLE };

  void read_loop() {
    RxState state = RxState::WAIT_DLE;
    uint8_t buf[256];
    std::vector<uint8_t> payload;

    while (running_.load() && rclcpp::ok()) {
      int n = read(serial_fd_, buf, sizeof(buf));

      serial_read_calls_++;

      if (n < 0) {
        serial_read_errors_++;
        RCLCPP_ERROR(this->get_logger(), "Failed to read from serial port");
        continue;
      }

      if (n == 0) {
        serial_timeouts_++;
        continue;
      }

      bytes_received_ += static_cast<uint64_t>(n);

      for (int i = 0; i < n; ++i) {
        uint8_t byte = buf[i];

        switch (state) {
        case RxState::WAIT_DLE:
          if (byte == 0x10) {
            state = RxState::WAIT_STX;
          }
          break;

        case RxState::WAIT_STX:
          if (byte == 0x02) {
            payload.clear();
            state = RxState::IN_FRAME;
          } else if (byte == 0x10) {
            state = RxState::WAIT_STX;
          } else {
            framing_errors_++;
            state = RxState::WAIT_DLE;
          }
          break;

        case RxState::IN_FRAME:
          if (byte == 0x10) {
            state = RxState::AFTER_DLE;
          } else {
            if (payload.size() >= 500) {
              frames_too_long_++;
              RCLCPP_ERROR(this->get_logger(), "Packet too long");
              payload.clear();
              state = RxState::WAIT_DLE;
            } else {
              payload.push_back(byte);
            }
          }
          break;

        case RxState::AFTER_DLE:
          if (byte == 0x10) {
            payload.push_back(0x10);
            state = RxState::IN_FRAME;
          } else if (byte == 0x03) {
            auto now = this->get_clock()->now();
            frames_detected_++;
            push_packet(std::move(payload), now);
            payload.clear();
            state = RxState::WAIT_DLE;
          } else if (byte == 0x02) {
            payload.clear();
            state = RxState::IN_FRAME;
          } else {
            framing_errors_++;
            payload.clear();
            state = RxState::WAIT_DLE;
          }
          break;
        }
      }
    }
  }

  void push_packet(std::vector<uint8_t> payload, const rclcpp::Time &stamp) {
    bool dropped = false;
    uint64_t dropped_total = 0;

    {
      std::lock_guard<std::mutex> lock(queue_mutex_);

      if (packet_queue_.size() >= MAX_QUEUE_SIZE) {
        packet_queue_.pop_front();
        dropped_total = ++dropped_raw_packets_;
        dropped = true;
      }

      packet_queue_.push_back({std::move(payload), stamp});
      raw_packets_queued_++;

      const uint64_t current_depth = packet_queue_.size();
      uint64_t old_max = max_queue_depth_.load();

      while (current_depth > old_max && !max_queue_depth_.compare_exchange_weak(old_max, current_depth)) {}
    }

    queue_cv_.notify_one();

    if (dropped) {
      RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Raw packet queue full. Dropping oldest packet. Total dropped: %llu",
          static_cast<unsigned long long>(dropped_total));
    }
  }

  std::vector<uint8_t> checksum(const std::vector<uint8_t> &payload) {
    uint32_t sum = 0xFFFF;

    for (uint8_t b : payload) {
      sum += b;
    }

    sum &= 0xFFFF;

    return {
        static_cast<uint8_t>(sum & 0xFF),       // low
        static_cast<uint8_t>((sum >> 8) & 0xFF) // high
    };
  }

  void processing_loop() {
    while (running_.load() && rclcpp::ok()) {
      RawPacket pkt;

      {
        std::unique_lock<std::mutex> lock(queue_mutex_);

        queue_cv_.wait(
            lock, [&]() { return !packet_queue_.empty() || !running_.load(); });

        if (!running_.load() && packet_queue_.empty()) {
          break;
        }

        pkt = std::move(packet_queue_.front());
        packet_queue_.pop_front();
      }

      process_packet(pkt.payload, pkt.timeStamp);
    }
  }

  void process_packet(const std::vector<uint8_t> &payload,
                      const rclcpp::Time &time_rcv) {
    packets_processed_++;

    if (payload.size() < 4) {
      packets_too_short_++;
      RCLCPP_ERROR(this->get_logger(), "Packet too short");
      return;
    }

    std::vector<uint8_t> body(payload.begin(), payload.end() - 2);
    std::vector<uint8_t> checksum_bytes = checksum(body);

    if (payload[payload.size() - 2] != checksum_bytes[0] ||
        payload[payload.size() - 1] != checksum_bytes[1]) {
      checksum_errors_++;
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                            "Checksum failed");
      return;
    }

    uint8_t addr = payload[0];
    uint8_t cmd = payload[1];
    std::vector<uint8_t> data(payload.begin() + 2, payload.end() - 2);

    switch (cmd) {
    case 0x26: // REP_SERIALNO
    {
      if (data.size() != 18) {
        RCLCPP_ERROR(this->get_logger(), "Invalid REP_SERIALNO size");
        return;
      }

      sensor_address_.store(addr);
      serial_number_ = static_cast<uint16_t>(data[0]) |
                       (static_cast<uint16_t>(data[1]) << 8);

      std::copy_n(data.begin() + 2, 16, sensor_id_.begin());

      RCLCPP_INFO(this->get_logger(), "Sensor address: %u", addr);
      RCLCPP_INFO(this->get_logger(), "Serial number: %u", serial_number_);

      if (auto_start_) {
        reset_acquisition_diagnostics();

        if(req_scan_auto_res()){
          streaming_enabled_.store(true);
          RCLCPP_INFO(this->get_logger(), "Auto-start enabled. Streaming started.");
        }else{
          streaming_enabled_.store(false);
          RCLCPP_ERROR(this->get_logger(), "Auto-Start enabled, but failed to start streaming");
        }
      }else{
        RCLCPP_INFO(this->get_logger(), "Sensor ready. Use /mag658/set_streaming service to start acquisition.");
      }
      break;
    }

    case 0x21: // REP_AUTO_SCAN_RESULT
      rep_auto_scan_result(data, time_rcv);
      break;

    default:
      unknown_commands_++;
      RCLCPP_ERROR(this->get_logger(), "Unknown command: %u", cmd);
      break;
    }
  }

  void rep_auto_scan_result(const std::vector<uint8_t> &data,
                            const rclcpp::Time &time_rcv) {
    if (data.size() < 16) {
      RCLCPP_ERROR(this->get_logger(), "REP_AUTO_SCAN_RESULT too short");
      return;
    }

    uint8_t rep_type = data[0];
    uint8_t status = data[1];

    size_t expected_size = 0;
    switch (rep_type) {
    case 1:
      expected_size = 16;
      break;
    case 2:
      expected_size = 16;
      break;
    case 3:
      expected_size = 25;
      break;
    default:
      RCLCPP_ERROR(this->get_logger(), "Invalid DATA_TYPE: %u", rep_type);
      return;
    }

    if (data.size() != expected_size) {
      RCLCPP_ERROR(this->get_logger(),
                   "Invalid REP_AUTO_SCAN_RESULT size: got %zu expected %zu",
                   data.size(), expected_size);
      return;
    }

    auto msg = mag658_msgs::msg::MagData();
    msg.header.stamp = time_rcv;
    msg.header.frame_id = frame_id_;

    msg.mag_x_microtesla = std::numeric_limits<double>::quiet_NaN();
    msg.mag_y_microtesla = std::numeric_limits<double>::quiet_NaN();
    msg.mag_z_microtesla = std::numeric_limits<double>::quiet_NaN();

    msg.accel_x_g = std::numeric_limits<double>::quiet_NaN();
    msg.accel_y_g = std::numeric_limits<double>::quiet_NaN();
    msg.accel_z_g = std::numeric_limits<double>::quiet_NaN();

    msg.temperature_celsius = std::numeric_limits<double>::quiet_NaN();

    uint32_t current_count = static_cast<uint32_t>(data[2]) |
                             (static_cast<uint32_t>(data[3]) << 8) |
                             (static_cast<uint32_t>(data[4]) << 16);

    msg.packet_number = current_count;
    update_packet_statistics(current_count, time_rcv);

    size_t idx = 5;
    bool any_requested_sensor_block_valid = false;

    // Magnetómetro
    if (rep_type == 1 || rep_type == 3) {
      if (idx + 8 >= data.size()) {
        RCLCPP_ERROR(this->get_logger(), "Magnetometer block out of bounds");
        return;
      }

      const bool mag_valid = ((status & 0x07) == 0x07);

      if (mag_valid) {
        msg.mag_x_microtesla = parse_24bit_signed(data, idx) * (524.287 / 8388607.0);
        msg.mag_y_microtesla = parse_24bit_signed(data, idx) * (524.287 / 8388607.0);
        msg.mag_z_microtesla = parse_24bit_signed(data, idx) * (524.287 / 8388607.0);
        any_requested_sensor_block_valid = true;
      } else {
        invalid_mag_packets_++;
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Invalid magnetometer data");
        idx += 9;
      }
    }

    // Acelerómetro
    if (rep_type == 2 || rep_type == 3) {
      if (idx + 8 >= data.size()) {
        RCLCPP_ERROR(this->get_logger(), "Accelerometer block out of bounds");
        return;
      }

      const bool accel_valid = ((status & 0x38) == 0x38);

      if (accel_valid) {
        msg.accel_x_g = parse_24bit_signed(data, idx) / 6700000.0;
        msg.accel_y_g = parse_24bit_signed(data, idx) / 6700000.0;
        msg.accel_z_g = parse_24bit_signed(data, idx) / 6700000.0;
        any_requested_sensor_block_valid = true;
      } else {
        invalid_accel_packets_++;
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Invalid accelerometer data");
        idx += 9;
      }
    }

    // Temperatura
    if (idx + 1 >= data.size()) {
      RCLCPP_ERROR(this->get_logger(), "Temperature field out of bounds");
      return;
    }

    const bool temp_valid = ((status & 0x40) == 0x40);

    msg.temperature_celsius = parse_temperature_celsius(data, idx);

    if (!temp_valid) {
      RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                            "Temperature validity bit is 0. Publishing decoded raw temperature anyway: %.2f C",
                            msg.temperature_celsius);
    }

    if (!any_requested_sensor_block_valid) {
      RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "No valid requested sensor block in REP_AUTO_SCAN_RESULT");
      return;
    }

    published_packets_++;
    publisher_->publish(msg);
  }

  void print_diagnostics() {
    const uint64_t serial_read_calls = serial_read_calls_.load();
    const uint64_t serial_timeouts = serial_timeouts_.load();
    const uint64_t serial_read_errors = serial_read_errors_.load();
    const uint64_t bytes_received = bytes_received_.load();

    const uint64_t frames_detected = frames_detected_.load();
    const uint64_t frames_too_long = frames_too_long_.load();
    const uint64_t framing_errors = framing_errors_.load();

    const uint64_t raw_packets_queued = raw_packets_queued_.load();
    const uint64_t dropped_raw_packets = dropped_raw_packets_.load();
    const uint64_t max_queue_depth = max_queue_depth_.load();

    const uint64_t packets_processed = packets_processed_.load();
    const uint64_t packets_too_short = packets_too_short_.load();
    const uint64_t checksum_errors = checksum_errors_.load();
    const uint64_t unknown_commands = unknown_commands_.load();

    const uint64_t autoscan = autoscan_packets_.load();
    const uint64_t published = published_packets_.load();
    const uint64_t lost = lost_packets_.load();
    const uint64_t duplicates = duplicate_packets_.load();
    const uint64_t out_of_order = out_of_order_packets_.load();

    const uint64_t invalid_mag = invalid_mag_packets_.load();
    const uint64_t invalid_accel = invalid_accel_packets_.load();

    double duration_s = 0.0;
    double mean_freq_hz = 0.0;
    double mean_dt_ms = 0.0;
    double jitter_ms = 0.0;
    double max_gap_ms = 0.0;

    {
      std::lock_guard<std::mutex> lock(diagnostics_mutex_);

      max_gap_ms = max_gap_s_ * 1000.0;

      if (has_first_autoscan_time_ && autoscan > 1) {
        duration_s = (last_autoscan_time_ - first_autoscan_time_).seconds();

        if (duration_s > 0.0) {
          mean_freq_hz = static_cast<double>(autoscan - 1) / duration_s;
        }
      }

      if (dt_samples_ > 0) {
        const double mean_dt = dt_sum_s_ / static_cast<double>(dt_samples_);
        const double mean_dt_sq = dt_sq_sum_s_ / static_cast<double>(dt_samples_);
        double variance = mean_dt_sq - mean_dt * mean_dt;

        if (variance < 0.0) {
          variance = 0.0;
        }

        mean_dt_ms = mean_dt * 1000.0;
        jitter_ms = std::sqrt(variance) * 1000.0;
      }
    }

    const uint64_t expected = autoscan + lost;
    double loss_percent = 0.0;

    if (expected > 0) {
      loss_percent = 100.0 * static_cast<double>(lost) /
                     static_cast<double>(expected);
    }

    auto diagnostics_msg = mag658_msgs::msg::CommDiagnostics();
    diagnostics_msg.header.stamp = this->now();
    diagnostics_msg.header.frame_id = frame_id_;

    diagnostics_msg.serial_read_calls = serial_read_calls;
    diagnostics_msg.serial_timeouts = serial_timeouts;
    diagnostics_msg.serial_read_errors = serial_read_errors;
    diagnostics_msg.bytes_received = bytes_received;

    diagnostics_msg.frames_detected = frames_detected;
    diagnostics_msg.frames_too_long = frames_too_long;
    diagnostics_msg.framing_errors = framing_errors;

    diagnostics_msg.raw_packets_queued = raw_packets_queued;
    diagnostics_msg.dropped_raw_packets = dropped_raw_packets;
    diagnostics_msg.max_queue_depth = max_queue_depth;
    diagnostics_msg.current_queue_depth = get_queue_size();

    diagnostics_msg.packets_processed = packets_processed;
    diagnostics_msg.packets_too_short = packets_too_short;
    diagnostics_msg.checksum_errors = checksum_errors;
    diagnostics_msg.unknown_commands = unknown_commands;

    diagnostics_msg.autoscan_packets = autoscan;
    diagnostics_msg.published_packets = published;
    diagnostics_msg.lost_packets = lost;
    diagnostics_msg.loss_percent = loss_percent;
    diagnostics_msg.duplicate_packets = duplicates;
    diagnostics_msg.out_of_order_packets = out_of_order;

    diagnostics_msg.invalid_mag_packets = invalid_mag;
    diagnostics_msg.invalid_accel_packets = invalid_accel;
    diagnostics_msg.invalid_temp_packets = invalid_temp_packets_.load();

    diagnostics_msg.duration_s = duration_s;
    diagnostics_msg.mean_frequency_hz = mean_freq_hz;
    diagnostics_msg.mean_dt_ms = mean_dt_ms;
    diagnostics_msg.jitter_ms = jitter_ms;
    diagnostics_msg.max_gap_ms = max_gap_ms;

    diagnostics_publisher_->publish(diagnostics_msg);

    RCLCPP_INFO(
        this->get_logger(),
        "\n"
        "MAG658 COMM DIAGNOSTICS\n"
        "Serial: read_calls=%llu timeouts=%llu read_errors=%llu bytes=%llu\n"
        "Frames: detected=%llu too_long=%llu framing_errors=%llu\n"
        "Queue: queued=%llu dropped=%llu max_depth=%llu current_depth=%zu\n"
        "Packets: processed=%llu too_short=%llu checksum_errors=%llu unknown_cmd=%llu\n"
        "Autoscan: received=%llu published=%llu lost=%llu loss=%.5f%% duplicate=%llu out_of_order=%llu\n"
        "Validity: invalid_mag=%llu invalid_accel=%llu\n"
        "Timing: duration=%.2f s freq=%.3f Hz mean_dt=%.3f ms jitter=%.3f ms max_gap=%.3f ms",
        static_cast<unsigned long long>(serial_read_calls),
        static_cast<unsigned long long>(serial_timeouts),
        static_cast<unsigned long long>(serial_read_errors),
        static_cast<unsigned long long>(bytes_received),

        static_cast<unsigned long long>(frames_detected),
        static_cast<unsigned long long>(frames_too_long),
        static_cast<unsigned long long>(framing_errors),

        static_cast<unsigned long long>(raw_packets_queued),
        static_cast<unsigned long long>(dropped_raw_packets),
        static_cast<unsigned long long>(max_queue_depth),
        get_queue_size(),

        static_cast<unsigned long long>(packets_processed),
        static_cast<unsigned long long>(packets_too_short),
        static_cast<unsigned long long>(checksum_errors),
        static_cast<unsigned long long>(unknown_commands),

        static_cast<unsigned long long>(autoscan),
        static_cast<unsigned long long>(published),
        static_cast<unsigned long long>(lost),
        loss_percent,
        static_cast<unsigned long long>(duplicates),
        static_cast<unsigned long long>(out_of_order),

        static_cast<unsigned long long>(invalid_mag),
        static_cast<unsigned long long>(invalid_accel),

        duration_s,
        mean_freq_hz,
        mean_dt_ms,
        jitter_ms,
        max_gap_ms);
  }

  // Profundidade atual da fila. Precisa do mutex porque quem pergunta e a
  // thread dos diagnosticos, nao a que mexe na fila.
  size_t get_queue_size() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    return packet_queue_.size();
  }

  // Poe a zero os contadores que dizem respeito a uma aquisicao.
  //
  // Chamado sempre que se liga o streaming. Os contadores de baixo nivel
  // (bytes lidos, erros de checksum) nao sao apagados de proposito: esses
  // dizem respeito a porta serie e valem para toda a vida do node.
  void reset_acquisition_diagnostics() {
    std::lock_guard<std::mutex> lock(diagnostics_mutex_);

    autoscan_packets_ = 0;
    published_packets_ = 0;

    lost_packets_ = 0;
    duplicate_packets_ = 0;
    out_of_order_packets_ = 0;

    invalid_mag_packets_ = 0;
    invalid_accel_packets_ = 0;
    invalid_temp_packets_ = 0;

    last_packet_number_ = 0;
    has_last_packet_number_ = false;

    first_autoscan_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
    last_autoscan_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
    previous_autoscan_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());

    has_first_autoscan_time_ = false;
    has_previous_autoscan_time_ = false;

    dt_sum_s_ = 0.0;
    dt_sq_sum_s_ = 0.0;
    max_gap_s_ = 0.0;
    dt_samples_ = 0;
  }

  // Atualiza as estatisticas com mais um pacote de auto-scan.
  //
  // Faz duas coisas: acumula os intervalos entre amostras, para depois dar a
  // frequencia media e o maior intervalo, e verifica a continuidade do
  // contador do sensor para saber se houve perdas.
  void update_packet_statistics(uint32_t current_count,
                                const rclcpp::Time &time_rcv) {
    std::lock_guard<std::mutex> lock(diagnostics_mutex_);

    autoscan_packets_++;

    if (!has_first_autoscan_time_) {
      first_autoscan_time_ = time_rcv;
      has_first_autoscan_time_ = true;
    }

    last_autoscan_time_ = time_rcv;

    if (has_previous_autoscan_time_) {
      double dt = (time_rcv - previous_autoscan_time_).seconds();

      // Guardam-se a soma e a soma dos quadrados, o que chega para calcular
      // media e desvio no fim sem ter de guardar todos os intervalos.
      if (dt > 0.0) {
        dt_sum_s_ += dt;
        dt_sq_sum_s_ += dt * dt;
        dt_samples_++;

        if (dt > max_gap_s_) {
          max_gap_s_ = dt;
        }
      }
    }

    previous_autoscan_time_ = time_rcv;
    has_previous_autoscan_time_ = true;

    // No primeiro pacote nao ha com o que comparar; guarda-se e sai.
    if (!has_last_packet_number_) {
      last_packet_number_ = current_count;
      has_last_packet_number_ = true;
      return;
    }

    // O campo CURRENT_COUNT do sensor e o numero de scans que ainda faltam,
    // por isso DESCE de um em um a cada trama. Comeca no scan_repeat_count
    // pedido e conta para tras. As contas abaixo sao todas em modulo, para o
    // caso de o contador dar a volta.
    constexpr uint32_t COUNTER_MODULO =
        0x1000000; // 24-bit counter: 0 to 0xFFFFFF

    uint32_t expected = (last_packet_number_ + COUNTER_MODULO - 1) %
                        COUNTER_MODULO;

    if (current_count == expected) {
      // Desceu exatamente uma unidade: e o caso normal, nao ha nada a somar.
    } else if (current_count == last_packet_number_) {
      // Mesmo numero outra vez: o sensor repetiu a trama.
      duplicate_packets_++;
    } else {
      // Quanto e que o contador desceu desde a ultima trama.
      uint32_t reverse_delta =
          (last_packet_number_ + COUNTER_MODULO - current_count) %
          COUNTER_MODULO;

      // Um salto para tras pequeno significa tramas perdidas pelo caminho:
      // faltam reverse_delta - 1. Um salto enorme, acima de metade da gama,
      // e mais provavel ser uma trama fora de ordem do que meio milhao de
      // pacotes perdidos de uma vez.
      if (reverse_delta > 1 && reverse_delta < (COUNTER_MODULO / 2)) {
        lost_packets_ += static_cast<uint64_t>(reverse_delta - 1);
      } else {
        out_of_order_packets_++;
      }
    }

    last_packet_number_ = current_count;
  }

  double parse_temperature_celsius(const std::vector<uint8_t> &data,
                                   size_t idx) {
    int32_t temp_raw =
        static_cast<int32_t>(static_cast<uint16_t>(data[idx]) |
                             (static_cast<uint16_t>(data[idx + 1]) << 8));

    temp_raw &= 0x03FF;      // 10 bits úteis
    if (temp_raw & 0x0200) { // bit de sinal dos 10 bits
      temp_raw |= ~0x03FF;
    }
    return ((((temp_raw * 3300.0) / 1024.0) - 500.0) / 10.0);
  }

  int32_t parse_24bit_signed(const std::vector<uint8_t> &data, size_t &idx) {
    if (idx + 2 >= data.size()) {
      return 0;
    }

    uint32_t raw = static_cast<uint32_t>(data[idx]) |
                   (static_cast<uint32_t>(data[idx + 1]) << 8) |
                   (static_cast<uint32_t>(data[idx + 2]) << 16);

    idx += 3;

    if (raw & 0x800000) {
      raw |= 0xFF000000;
    }

    return static_cast<int32_t>(raw);
  }
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Mag658Node>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

/**
 * @file mag658_node.cpp
 * @brief Driver ROS 2 do magnetometro e acelerometro MAG658.
 *
 * O sensor comunica em RS-422, atraves de um conversor para USB, com um
 * protocolo binario proprio: cada trama vem delimitada por DLE/STX e DLE/ETX
 * e termina num checksum de 16 bit.
 *
 * O node tem duas threads:
 *   - read_loop() le bytes da porta serie e monta tramas completas;
 *   - processing_loop() tira as tramas da fila, valida e publica.
 *
 * A separacao e de proposito. Se fosse tudo no mesmo ciclo, o tempo gasto a
 * validar checksums e a publicar seria tempo em que ninguem estaria a esvaziar
 * o buffer do sistema operativo, e os bytes que chegassem entretanto podiam
 * perder-se.
 *
 * A aquisicao liga-se e desliga-se pelo servico /mag658/set_streaming, e os
 * dados convertidos saem em /mag658/data como mag658_msgs/msg/MagData.
 *
 * Tipos de resposta suportados (parametro scan_data_type):
 *   1 - so magnetometro
 *   2 - so acelerometro
 *   3 - magnetometro e acelerometro (o que se usa)
 *
 * Enquadramento das tramas:
 *   0x10 0x02  <dados, com o 0x10 escrito duas vezes quando aparece>  0x10 0x03
 *
 * A carga util acaba num checksum de 2 bytes em little endian, que e a soma de
 * todos os bytes a partir de 0xFFFF, truncada a 16 bit.
 */

#include <cstdint>
#include <mag658_msgs/msg/mag_data.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <string>
#include <thread>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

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
  // -------------------------------------------------------------------------
  // Construtor
  // -------------------------------------------------------------------------
  /**
   * @brief Le os parametros, abre a porta serie, arranca as threads e pergunta
   *        ao sensor quem e.
   */
  Mag658Node() : Node("mag658_node") {
    // ----- Declarar e ler os parametros ROS 2 ------------------------------

    // Caminho do dispositivo. Convem usar /dev/serial/by-id/... e nao
    // /dev/ttyUSBx, que muda de numero conforme a ordem das ligacoes.
    this->declare_parameter<std::string>("port", "/dev/ttyUSB0");

    // Taxa de transmissao. So se aceitam as taxas normais do termios; se vier
    // outra coisa, avisa-se e usa-se 115200.
    this->declare_parameter<int>("baudrate", 115200);

    // frame_id que vai no header de cada MagData publicada.
    this->declare_parameter<std::string>("frame_id", "mag658");

    // Se true, arranca a aquisicao logo apos identificar o sensor.
    this->declare_parameter<bool>("auto_start", false);

    // Configuracao da aquisicao:
    //   scan_data_type     : 1=magnetometro, 2=acelerometro, 3=ambos
    //   scan_average_count : medias internas por amostra publicada
    //   scan_repeat_count  : numero de scans; 0xFFFFFF equivale a continuo
    //   scan_time_delay    : pausa entre scans, em ms
    //   scan_start_delay   : atraso antes do primeiro scan, em ms
    //
    // Atencao ao scan_time_delay: e a pausa *entre* aquisicoes e nao o periodo
    // de amostragem, porque a cada trama acresce o tempo da propria medicao.
    this->declare_parameter<int>("scan_data_type", 3);
    this->declare_parameter<int>("scan_average_count", 1);
    this->declare_parameter<int>("scan_repeat_count", 0xFFFFFF);
    this->declare_parameter<int>("scan_time_delay", 100);
    this->declare_parameter<int>("scan_start_delay", 100);

    // Espera opcional depois de abrir a porta e antes de enviar comandos. O
    // sensor precisa de alguns segundos desde que e alimentado ate dar dados.
    this->declare_parameter<int>("startup_delay_ms", 0);

    // ----- Guardar os valores lidos ----------------------------------------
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

    // ----- Criar o publisher e o servico -----------------------------------

    // SensorDataQoS: num fluxo de sensor interessa mais a amostra mais recente
    // do que garantir a entrega de todas as anteriores.
    publisher_ = this->create_publisher<mag658_msgs::msg::MagData>(
        "mag658/data", rclcpp::SensorDataQoS());

    // Servico para ligar (true) e desligar (false) a aquisicao.
    streaming_service_ = this->create_service<std_srvs::srv::SetBool>(
    "mag658/set_streaming",
    std::bind(&Mag658Node::set_streaming_callback, this, std::placeholders::_1, std::placeholders::_2));

    // ----- Abrir a porta serie ---------------------------------------------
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

    // ----- Arrancar as threads ---------------------------------------------

    // Thread de processamento: tira pacotes da fila, valida e publica.
    processing_thread_ = std::thread(&Mag658Node::processing_loop, this);

    // Thread de leitura: le bytes da porta serie e monta as tramas.
    read_thread_ = std::thread(&Mag658Node::read_loop, this);

    // ----- Perguntar ao sensor quem e --------------------------------------
    // REQ_SERIALNO em broadcast (endereco 0xFF). A resposta traz o endereco do
    // sensor, sem o qual nenhum outro pedido pode ser construido.
    if(!req_serialno()){
      RCLCPP_ERROR(this->get_logger(), "Failed to send serial number request");
    }
  }

  // -------------------------------------------------------------------------
  // Destrutor
  // -------------------------------------------------------------------------
  /**
   * @brief Manda parar a aquisicao, encerra as threads e fecha a porta serie.
   */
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
  // -------------------------------------------------------------------------
  // Variaveis membro
  // -------------------------------------------------------------------------

  int serial_fd_ = -1;                     ///< File descriptor da porta serie.
  std::atomic<uint8_t> sensor_address_{0}; ///< Endereco vindo do REP_SERIALNO.
  uint16_t serial_number_ = 0;             ///< Numero de serie do sensor.
  std::array<uint8_t, 16> sensor_id_{};    ///< ID unico de 16 bytes.
  std::atomic<bool> running_{true};        ///< Passa a false para as threads sairem.

  std::thread read_thread_;                ///< Le bytes da porta serie.
  std::thread processing_thread_;          ///< Interpreta as tramas ja montadas.

  std::mutex serial_write_mutex_;          ///< Protege escritas simultaneas na porta.

  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr streaming_service_;

  std::atomic<bool> streaming_enabled_{false}; ///< Estado atual da aquisicao.

  std::string frame_id_{"mag658"};         ///< Referencial dos headers de MagData.
  bool auto_start_{false};                 ///< Arrancar a aquisicao sozinho.

  int scan_data_type_{3};                  ///< 1=mag, 2=accel, 3=ambos.
  uint32_t scan_average_count_{1};         ///< Medias internas por amostra.
  uint32_t scan_repeat_count_{0xFFFFFF};   ///< Numero de scans; 0xFFFFFF = continuo.
  uint32_t scan_time_delay_{100};          ///< Pausa entre scans, em ms.
  uint32_t scan_start_delay_{100};         ///< Atraso antes do primeiro scan, em ms.

  /**
   * @brief Carga util de uma trama, com a hora a que chegou.
   *
   * Os bytes de enquadramento ja foram retirados, mas o checksum ainda la esta:
   * so e validado mais tarde, no process_packet().
   */
  struct RawPacket {
    std::vector<uint8_t> payload;
    rclcpp::Time timeStamp;
  };

  // Fila que liga a thread de leitura a thread de processamento.
  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<RawPacket> packet_queue_;

  // Limite para evitar crescimento infinito de memoria se o parsing atrasar.
  static constexpr size_t MAX_QUEUE_SIZE = 1000;
  std::atomic<uint64_t> dropped_raw_packets_{0};

  rclcpp::Publisher<mag658_msgs::msg::MagData>::SharedPtr publisher_;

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

  // Configura a porta serie em modo raw: sem eco, sem processamento de texto.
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

  // Recebe um payload do protocolo e acrescenta framing + checksum.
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

  // Estados usados para reconhecer o enquadramento DLE/STX ... DLE/ETX.
  enum class RxState { WAIT_DLE, WAIT_STX, IN_FRAME, AFTER_DLE };

  // Le bytes da porta serie e monta pacotes completos.
  void read_loop() {
    RxState state = RxState::WAIT_DLE;
    uint8_t buf[256];
    std::vector<uint8_t> payload;

    while (running_.load() && rclcpp::ok()) {
      int n = read(serial_fd_, buf, sizeof(buf));

      if (n < 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to read from serial port");
        continue;
      }

      if (n == 0) {
        continue;
      }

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
            state = RxState::WAIT_DLE;
          }
          break;

        case RxState::IN_FRAME:
          if (byte == 0x10) {
            state = RxState::AFTER_DLE;
          } else {
            if (payload.size() > 500) {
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
            push_packet(std::move(payload), now);
            payload.clear();
            state = RxState::WAIT_DLE;
          } else if (byte == 0x02) {
            payload.clear();
            state = RxState::IN_FRAME;
          } else {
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

  // Retira pacotes da fila e chama o parser principal.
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

  // Valida checksum, identifica o comando e envia para o parser certo.
  void process_packet(const std::vector<uint8_t> &payload,
                      const rclcpp::Time &time_rcv) {

    if (payload.size() < 4) {
      RCLCPP_ERROR(this->get_logger(), "Packet too short");
      return;
    }

    std::vector<uint8_t> body(payload.begin(), payload.end() - 2);
    std::vector<uint8_t> checksum_bytes = checksum(body);

    if (payload[payload.size() - 2] != checksum_bytes[0] ||
        payload[payload.size() - 1] != checksum_bytes[1]) {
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
      RCLCPP_ERROR(this->get_logger(), "Unknown command: %u", cmd);
      break;
    }
  }

  // Converte REP_AUTO_SCAN_RESULT para MagData.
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

    publisher_->publish(msg);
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

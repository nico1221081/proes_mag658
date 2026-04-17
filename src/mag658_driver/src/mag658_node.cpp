#include <cstdint>
#include <rclcpp/rclcpp.hpp>
#include <mag658_msgs/msg/mag_data.hpp>

#include <string>
#include <thread>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <algorithm>
#include <vector>


class Mag658Node : public rclcpp::Node
{
public:
    // Constructor
    Mag658Node() : Node("mag658_node")
    {
        // Declaração dos parâmetros do nó
        this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
        this->declare_parameter<int>("baudrate", 115200);
        
        
        // Obtenção dos parâmetros do nó
        std::string port = this->get_parameter("port").as_string();
        int baudrate = this->get_parameter("baudrate").as_int();

        // Criação do publisher
        publisher_ = this->create_publisher<mag658_msgs::msg::MagData>("mag658/data", 10);

        // Abertura da porta serial
        if (!open_serial_port(port, baudrate)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open serial port %s", port.c_str());
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Opened serial port %s at %d baud", port.c_str(), baudrate);

        // Start serial read thread
        read_thread_ = std::thread(&Mag658Node::read_loop, this);

        // Send start request
        req_serialno();
    }

    ~Mag658Node() {
      running_ = false;

      if (read_thread_.joinable()) {
        read_thread_.join();
      }

      if (serial_fd_ >= 0) {
        close(serial_fd_);
        serial_fd_ = -1;
      }
    }

private:
    int serial_fd_ = -1;
    uint8_t sensor_address_ = 0;
    uint16_t serial_number_ = 0;
    std::array<uint8_t, 16> sensor_id_{};
    std::atomic<bool> running_{true};

    std::thread read_thread_;
    rclcpp::Publisher<mag658_msgs::msg::MagData>::SharedPtr publisher_;

    bool open_serial_port(const std::string& port, int baudrate)
    {
        serial_fd_ = open(port.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
        if (serial_fd_ < 0) {
            return false;
        }

        struct termios tty;
        if (tcgetattr(serial_fd_, &tty) != 0) {
            return false;
        }

        int speed = B115200;
        switch (baudrate) {
            case 9600: speed = B9600; break;
            case 19200: speed = B19200; break;
            case 38400: speed = B38400; break;
            case 57600: speed = B57600; break;
            case 115200: speed = B115200; break;
        }

        cfsetospeed(&tty, speed);
        cfsetispeed(&tty, speed);

        tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
        tty.c_iflag &= ~IGNBRK;
        tty.c_lflag = 0;
        tty.c_oflag = 0;
        tty.c_cc[VMIN]  = 0;
        tty.c_cc[VTIME] = 1;
        tty.c_iflag &= ~(IXON | IXOFF | IXANY);
        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cflag &= ~(PARENB | PARODD);
        tty.c_cflag &= ~CSTOPB;
        tty.c_cflag &= ~CRTSCTS;

        if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
            return false;
        }
        return true;
    }

    void send_payload(const std::vector<uint8_t> &payload) {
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

      size_t total_written = 0;
      while (total_written < frame.size()) {
        ssize_t written = write(serial_fd_, frame.data() + total_written,
                                frame.size() - total_written);

        if (written < 0) {
          RCLCPP_ERROR(this->get_logger(), "Failed to write to serial port");
          return;
        }

        if (written == 0) {
          RCLCPP_ERROR(this->get_logger(), "Serial port wrote 0 bytes");
          return;
        }

        total_written += static_cast<size_t>(written);
      }
    }

    void req_serialno()
    {
        std::vector<uint8_t> payload;
        payload.push_back(0xFF);
        payload.push_back(0x0E);

        send_payload(payload);
        RCLCPP_INFO(this->get_logger(), "Sent serial number request.");   
    }

    // Recebe um número de 32 bits e escreve os 3 bytes menos significativos em buf
    //Serve para montar campos do protocolo do sensor, que usa números em 3 bytes.
    void int_to_3_bytes(uint32_t val, std::vector<uint8_t>& buf)
    {
        buf.push_back(val & 0xFF);
        buf.push_back((val >> 8) & 0xFF);
        buf.push_back((val >> 16) & 0xFF);
    }

    void req_scan_auto_res()
    {
        uint8_t dat_type = 3; // 1 = Mag only, 2 = Accel only, 3 = Mag + Accel
        uint32_t avrg_cnt = 1;
        uint32_t repeat_cnt = 1000; 
        uint32_t time_del = 10;
        uint32_t start_del = 10;

        std::vector<uint8_t> payload;
        
        payload.push_back(sensor_address_);
        payload.push_back(0x04);
        payload.push_back(dat_type);
        int_to_3_bytes(avrg_cnt, payload);
        int_to_3_bytes(repeat_cnt, payload);
        int_to_3_bytes(time_del, payload);
        int_to_3_bytes(start_del, payload);

        send_payload(payload);
        RCLCPP_INFO(this->get_logger(), "Sent auto-scan request.");
    }

    enum class RxState {
    WAIT_DLE,
    WAIT_STX,
    IN_FRAME,
    AFTER_DLE
};

    void read_loop() {
      RxState state = RxState::WAIT_DLE;
      uint8_t buf[256];
      std::vector<uint8_t> payload;

      while (running_ && rclcpp::ok()) {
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
                }else{
                    payload.push_back(byte);
                }
            }
            break;

          case RxState::AFTER_DLE:
            if (byte == 0x10) {
              payload.push_back(0x10);
              state = RxState::IN_FRAME;
            } else if (byte == 0x03) {
              process_packet(payload);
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

    std::vector<uint8_t> checksum(const std::vector<uint8_t>& payload)
    {
        uint32_t sum = 0xFFFF;

        for (uint8_t b : payload) {
            sum += b;
        }

        sum &= 0xFFFF;

        return {
            static_cast<uint8_t>(sum & 0xFF),         // low
            static_cast<uint8_t>((sum >> 8) & 0xFF)   // high
        };
    }

    void process_packet(const std::vector<uint8_t> &payload) {
      if (payload.size() < 4) {
        RCLCPP_ERROR(this->get_logger(), "Packet too short");
        return;
      }

      std::vector<uint8_t> body(payload.begin(), payload.end() - 2);
      std::vector<uint8_t> checksum_bytes = checksum(body);

      if (payload[payload.size() - 2] != checksum_bytes[0] ||
          payload[payload.size() - 1] != checksum_bytes[1]) {
        RCLCPP_ERROR(this->get_logger(), "Checksum failed");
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

        sensor_address_ = addr;
        serial_number_ = static_cast<uint16_t>(data[0]) |
                         (static_cast<uint16_t>(data[1]) << 8);

        std::copy_n(data.begin() + 2, 16, sensor_id_.begin());

        RCLCPP_INFO(this->get_logger(), "Sensor address: %u", sensor_address_);
        RCLCPP_INFO(this->get_logger(), "Serial number: %u", serial_number_);

        req_scan_auto_res();
        break;
      }

      case 0x21: // REP_AUTO_SCAN_RESULT
        rep_auto_scan_result(data);
        break;

      default:
        RCLCPP_ERROR(this->get_logger(), "Unknown command: %u", cmd);
        break;
      }
    }

    void rep_auto_scan_result(const std::vector<uint8_t> &data) {
      if (data.size() < 16) {
        RCLCPP_ERROR(this->get_logger(), "REP_AUTO_SCAN_RESULT too short");
        return;
      }

      uint8_t rep_type = data[0];
      uint8_t status = data[1];

      size_t expected_size = 0;
      switch (rep_type) {
      case 1:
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
      msg.header.stamp = this->get_clock()->now();
      msg.header.frame_id = "mag658";

      uint32_t current_count = static_cast<uint32_t>(data[2]) |
                               (static_cast<uint32_t>(data[3]) << 8) |
                               (static_cast<uint32_t>(data[4]) << 16);

      msg.packet_number = static_cast<int32_t>(current_count);

      size_t idx = 5;

      if (rep_type == 1 || rep_type == 3) {
        if ((status & 0x07) != 0x07) {
          RCLCPP_ERROR(this->get_logger(), "Invalid magnetometer data");
          return;
        }

        // Valor em microtesla
        msg.mag_x = parse_24bit_signed(data, idx) * (524.287/8388607.0);
        msg.mag_y = parse_24bit_signed(data, idx) * (524.287/8388607.0);
        msg.mag_z = parse_24bit_signed(data, idx) * (524.287/8388607.0);
      }

      if (rep_type == 2 || rep_type == 3) {
        if ((status & 0x38) != 0x38) {
          RCLCPP_ERROR(this->get_logger(), "Invalid accelerometer data");
          return;
        }

        msg.accel_x = parse_24bit_signed(data, idx) / 6700000.0;
        msg.accel_y = parse_24bit_signed(data, idx) / 6700000.0;
        msg.accel_z = parse_24bit_signed(data, idx) / 6700000.0;
      }

      if ((status & 0x40) != 0x40) {
        RCLCPP_ERROR(this->get_logger(), "Invalid temperature data");
        return;
      }

      if (idx + 1 >= data.size()) {
        RCLCPP_ERROR(this->get_logger(), "Temperature field out of bounds");
        return;
      }

      int32_t temp_raw =
          static_cast<int32_t>(static_cast<uint16_t>(data[idx]) |
                               (static_cast<uint16_t>(data[idx + 1]) << 8));

      temp_raw &= 0x03FF;      // 10 bits úteis
      if (temp_raw & 0x0200) { // bit de sinal do campo de 10 bits
        temp_raw |= ~0x03FF;
      }

      msg.temperature = ((((temp_raw * 3300.0) / 1024.0) - 500.0) / 10.0);

      publisher_->publish(msg);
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

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Mag658Node>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
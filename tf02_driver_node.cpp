#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "serial_driver/serial_driver.hpp" // 使用ROS2的serial_driver
#include "tof_driver.h"  // 这是你自己写的 ToFSensor 驱动类

using namespace std::chrono_literals;

class TF02DriverNode : public rclcpp::Node {
public:
    TF02DriverNode() : Node("tf02_driver_node") {
        // 声明参数
        this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
        this->declare_parameter<int>("baud_rate", 115200);
        this->declare_parameter<std::string>("frame_id", "tf02_link");

        // 获取参数
        std::string port_name = this->get_parameter("port").as_string();
        int baud_rate = this->get_parameter("baud_rate").as_int();
        frame_id_ = this->get_parameter("frame_id").as_string();

        // 使用 serial_driver 初始化串口
        try {
            serial_port_ = std::make_unique<drivers::serial_driver::SerialDriver>();
            drivers::serial_driver::SerialPortConfig config(
                baud_rate,
                drivers::serial_driver::FlowControl::NONE,
                drivers::serial_driver::Parity::NONE,
                drivers::serial_driver::StopBits::ONE
            );
            serial_port_->init_port(port_name, config);
            if (!serial_port_->is_open()) {
                throw std::runtime_error("Serial port could not be opened.");
            }
        } catch (const std::exception& e) {
            RCLCPP_FATAL(this->get_logger(), "Failed to open TF02 port %s: %s", port_name.c_str(), e.what());
            rclcpp::shutdown();
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Successfully opened TF02 port: %s", port_name.c_str());

        // 创建发布者
        range_pub_ = this->create_publisher<sensor_msgs::msg::Range>("/tf02/range", 10);

        // 创建一个定时器来读取和发布数据
        timer_ = this->create_wall_timer(
            100ms, // 对应10Hz
            std::bind(&TF02DriverNode::readAndPublish, this));
    }

    ~TF02DriverNode() {
        if (serial_port_ && serial_port_->is_open()) {
            serial_port_->close();
        }
    }

private:
    void readAndPublish() {
        std::vector<uint8_t> buffer(9);
        try {
            // 从串口读取9个字节
            size_t bytes_read = serial_port_->read(buffer);

            if (bytes_read >= 9) {
                // 寻找帧头 0x59 0x59
                for (size_t i = 0; i <= bytes_read - 9; ++i) {
                    if (buffer[i] == 0x59 && buffer[i+1] == 0x59) {
                        uint16_t distance_cm = buffer[i+2] | (buffer[i+3] << 8);
                        float distance_m = static_cast<float>(distance_cm) / 100.0f;

                        auto msg = std::make_unique<sensor_msgs::msg::Range>();
                        msg->header.stamp = this->get_clock()->now();
                        msg->header.frame_id = frame_id_;
                        msg->radiation_type = sensor_msgs::msg::Range::INFRARED;
                        msg->field_of_view = 0.05; // TF02 约3度视场角
                        msg->min_range = 0.05;     // TF02 最小量程
                        msg->max_range = 16.0;     // TF02 最大量程
                        msg->range = distance_m;

                        range_pub_->publish(std::move(msg));
                        return; // 成功处理一帧后退出
                    }
                }
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Error reading from serial port: %s", e.what());
        }
    }

    std::unique_ptr<drivers::serial_driver::SerialDriver> serial_port_;
    std::unique_ptr<ToFSensor> tof_sensor_;
    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::string frame_id_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TF02DriverNode>());
    rclcpp::shutdown();
    return 0;
}
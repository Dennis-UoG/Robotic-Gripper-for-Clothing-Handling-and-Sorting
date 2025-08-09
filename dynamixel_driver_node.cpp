#include <rclcpp/rclcpp.hpp>
#include <dynamixel_sdk/dynamixel_sdk.h>
#include "gripper_control/msg/gripper_command.hpp"

#include <memory>
#include <string>

class DynamixelDriverNode : public rclcpp::Node {
public:
    DynamixelDriverNode() : Node("dynamixel_driver_node"), port_handler_(nullptr), packet_handler_(nullptr) {
        // Get parameters
        this->declare_parameter<std::string>("port", "/dev/ttyUSB1");
        this->declare_parameter<int>("baud_rate", 57600);
        this->declare_parameter<int>("dxl_id", 1);

        std::string port_name = this->get_parameter("port").as_string();
        int baud_rate = this->get_parameter("baud_rate").as_int();
        DXL_ID = this->get_parameter("dxl_id").as_int();

        // Initialize Dynamixel SDK
        port_handler_ = dynamixel::PortHandler::getPortHandler(port_name.c_str());
        packet_handler_ = dynamixel::PacketHandler::getPacketHandler(2.0);

        if (!port_handler_->openPort()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open Dynamixel port");
            rclcpp::shutdown();
            return;
        }

        if (!port_handler_->setBaudRate(baud_rate)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to set baud rate");
            rclcpp::shutdown();
            return;
        }

        // Enable torque
        enableTorque(true);

        // Subscribe to commands
        command_sub_ = this->create_subscription<gripper_control::msg::GripperCommand>(
            "/gripper_command", 10, std::bind(&DynamixelDriverNode::commandCallback, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(), "Dynamixel driver node ready.");
    }

    ~DynamixelDriverNode() {
        if (port_handler_ != nullptr) {
            enableTorque(false);
            port_handler_->closePort();
            RCLCPP_INFO(this->get_logger(), "Dynamixel port closed.");
        }
    }

private:
    void commandCallback(const gripper_control::msg::GripperCommand::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Received command: %s", msg->command.c_str());
        if (msg->command == "start") {
            setPosition(CLOSE_POSITION);
        } else if (msg->command == "stop") {
            uint32_t current_pos = getCurrentPosition();
            setPosition(current_pos);
        } else if (msg->command == "adjust") {
            setPosition(CLOSE_POSITION);
        } else if (msg->command == "release") {
            setPosition(OPEN_POSITION);
        }
    }

    // Dynamixel settings (can be made ROS parameters)
    int DXL_ID = 1;
    const uint16_t ADDR_TORQUE_ENABLE = 64;
    const uint16_t ADDR_GOAL_POSITION = 116;
    const uint16_t ADDR_PRESENT_POSITION = 132;
    const uint32_t OPEN_POSITION = 1000;
    const uint32_t CLOSE_POSITION = 3000;

    rclcpp::Subscription<gripper_control::msg::GripperCommand>::SharedPtr command_sub_;
    dynamixel::PortHandler* port_handler_;
    dynamixel::PacketHandler* packet_handler_;

    void enableTorque(bool enable) {
        packet_handler_->write1ByteTxRx(port_handler_, DXL_ID, ADDR_TORQUE_ENABLE, enable, nullptr);
    }

    void setPosition(uint32_t position) {
        uint8_t dxl_error = 0;
        int dxl_result = packet_handler_->write4ByteTxRx(port_handler_, DXL_ID, ADDR_GOAL_POSITION, position, &dxl_error);
        if (dxl_result != COMM_SUCCESS) {
            RCLCPP_ERROR(this->get_logger(), "Failed to set position: %s", packet_handler_->getTxRxResult(dxl_result));
        } else if (dxl_error != 0) {
            RCLCPP_ERROR(this->get_logger(), "Dynamixel error: %s", packet_handler_->getRxPacketError(dxl_error));
        }
    }

    uint32_t getCurrentPosition() {
        uint32_t position = 0;
        uint8_t dxl_error = 0;
        int dxl_result = packet_handler_->read4ByteTxRx(port_handler_, DXL_ID, ADDR_PRESENT_POSITION, &position, &dxl_error);
        if (dxl_result != COMM_SUCCESS) {
            RCLCPP_ERROR(this->get_logger(), "Failed to get position: %s", packet_handler_->getTxRxResult(dxl_result));
        } else if (dxl_error != 0) {
            RCLCPP_ERROR(this->get_logger(), "Dynamixel error on get position: %s", packet_handler_->getRxPacketError(dxl_error));
        }
        return position;
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DynamixelDriverNode>());
    rclcpp::shutdown();
    return 0;
}
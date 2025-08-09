#ifndef TOF_DRIVER_H
#define TOF_DRIVER_H

#include <string>
#include <vector>
#include <memory>
#include <optional>

// This class now depends on the ROS 2 serial_driver package.
// Ensure 'serial_driver' is listed as a dependency in your package.xml and CMakeLists.txt.
#include "serial_driver/serial_driver.hpp"
/**
 * @class ToFSensor
 * @brief A driver class for TF-series LiDAR sensors (like TF02-Pro).
 *
 * This class encapsulates the logic for initializing a serial port,
 * reading and parsing data frames from the sensor using the ROS 2 'serial_driver'.
 * It is designed to be used within a ROS 2 node.
 */
class ToFSensor {
public:
    /**
     * @struct LidarReading
     * @brief Holds a single parsed data frame from the LiDAR sensor.
     */
    struct LidarReading {
        float range;      // Distance in meters
        uint16_t strength;  // Signal strength (0-65535)
        float temperature;  // Chip temperature in degrees Celsius
    };

    /**
     * @brief Constructs a ToFSensor instance.
     * @param serial_port A pointer to an opened and configured `SerialDriver` instance.
     *                    The ToFSensor does not take ownership of the pointer.
     */
    explicit ToFSensor(drivers::serial_driver::SerialDriver* serial_port);

    /**
     * @brief Virtual destructor.
     */
    virtual ~ToFSensor() = default;

    /**
     * @brief Attempts to read and parse one complete data frame from the serial port.
     *
     * This method will read from the serial port, search for the 9-byte TF02
     * frame header (0x59 0x59), and validate the checksum.
     *
     * @return A std::optional containing the LidarReading on success, or std::nullopt
     *         if a complete, valid frame could not be read. This is a non-blocking call.
     */
    std::optional<LidarReading> readFrame();

private:
    /**
     * @brief Parses a 9-byte buffer into a LidarReading struct and validates checksum.
     * @param frame_buffer A vector containing exactly 9 bytes of a potential frame.
     * @return A std::optional containing the LidarReading if parsing and checksum are successful.
     */
    static std::optional<LidarReading> parseFrame(const std::vector<uint8_t>& frame_buffer);

    drivers::serial_driver::SerialDriver* serial_port_;

    // TF02 protocol constants
    static constexpr size_t FRAME_LENGTH = 9;
    static constexpr uint8_t HEADER_BYTE = 0x59;
};

#endif // TOF_DRIVER_H


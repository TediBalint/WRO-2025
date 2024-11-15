#include "Sensors.h"

namespace robot
{
    Sensors::Sensors(const std::string &left_color_sensor_port, const std::string &right_color_sensor_port, const std::string &gyro_sensor_port) 
    : leftColorSensor(left_color_sensor_port), rightColorSensor(right_color_sensor_port), gyroSensor(gyro_sensor_port)
    {
    }
}
#include "Sensors.h"

namespace Robot
{
    Sensors::Sensors(const string &left_color_sensor_port, const string &right_color_sensor_port, const string &gyro_sensor_port) 
    : leftColorSensor(left_color_sensor_port), rightColorSensor(right_color_sensor_port), gyroSensor(gyro_sensor_port)
    {
    }
}
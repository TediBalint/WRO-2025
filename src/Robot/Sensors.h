#ifndef SENSORS_H
#define SENSORS_H

#include "EV3Fast/Devices/Sensors/ColorSensor.h"
#include "EV3Fast/Devices/Sensors/GyroSensor.h"


namespace robot
{
    class Sensors
    {
        public:
            ev3fast::ColorSensor leftColorSensor;
            ev3fast::ColorSensor rightColorSensor;
            ev3fast::ColorSensor rearColorSensor;
            ev3fast::GyroSensor gyroSensor;
            Sensors
            (
                const std::string& left_color_sensor_port, const std::string& right_color_sensor_port,
                const std::string& gyro_sensor_port, const std::string& rear_color_sensor_port
            );
    };
}

#endif // !SENSORS_H

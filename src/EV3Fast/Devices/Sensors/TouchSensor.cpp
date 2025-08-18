#include "TouchSensor.h"
#include <iostream>

namespace ev3fast
{
    TouchSensor::TouchSensor(const std::string& port)  : Sensor(port, "lego-ev3-touch")
    {
        _fd_pressed = open_fd("value0", O_RDONLY);
    }
    bool TouchSensor::isPressed()
    {
        return read_c_string(_fd_pressed, 1)[0] == '1';
    }
    void TouchSensor::TouchStart()
    {
        while(true)
        {
            if(read_c_string(_fd_pressed, 1)[0] == '1') break;
        }
    }
}

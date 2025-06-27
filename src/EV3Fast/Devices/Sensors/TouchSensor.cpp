#include "TouchSensor.h"
#include <iostream>

namespace ev3fast
{
    TouchSensor::TouchSensor()  : Sensor("ev3-ports:in2", "lego-ev3-touch")
    {
        _fd_pressed = open_fd("value0", O_RDONLY);
    }
    bool TouchSensor::isPressed()
    {
        // std::cerr << read_c_string(_fd_pressed, 1) << "\n";
        return read_c_string(_fd_pressed, 1)[0] == '1';
        // value0
    }
    void TouchSensor::TouchStart()
    {
        while(true)
        {
            if(read_c_string(_fd_pressed, 1)[0] == '1') break;
        }
    }
}

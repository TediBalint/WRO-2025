#ifndef TOUCHSENSOR_H
#define TOUCHSENSOR_H

#include <string>
#include <utility>
#include <fstream>
#include <cmath>
#include "EV3Fast/Devices/Sensor.h"



namespace ev3fast
{
    // aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa
    class TouchSensor : public Sensor 
    {

        public:
            TouchSensor();
            bool isPressed();
            void TouchStart();

            int _fd_pressed;
    };  

}

#endif // TOUCHSENSOR_H

#ifndef MEDIUMMOTOR_H
#define MEDIUMMOTOR_H

#include "EV3Fast/Devices/Motor.h"
#include <string>

namespace ev3fast
{
    class MediumMotor : public Motor
    {
        public:
            MediumMotor(const std::string& port);
    };
}

#endif //  MEDIUMMOTOR_H

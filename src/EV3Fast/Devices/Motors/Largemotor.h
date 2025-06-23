#ifndef LARGEMOTOR_H
#define LARGEMOTOR_H

#include "EV3Fast/Devices/Motor.h"
#include <string>

namespace ev3fast
{
    class LargeMotor : public Motor
    {
        public:
            LargeMotor(const std::string& port);
    };
}

#endif //  LARGEMOTOR_H

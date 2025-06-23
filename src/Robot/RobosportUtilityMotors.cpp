#include "RobosportUtilityMotors.h"

namespace robot
{
    RobosportUtilityMotors::RobosportUtilityMotors(const std::string &util_motor1_port, const std::string &util_motor2_port)
    : utilMotor1(util_motor1_port), utilMotor2(util_motor2_port)
    {
    }
    void RobosportUtilityMotors::StartMotors()
    {        
        utilMotor1.run_forever(1500);
    }
}
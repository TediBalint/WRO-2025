#include "TurnTwoWheelPid.h"
#include "MotorControl/PidController.h"

namespace robot
{
    TurnTwoWheelPid::TurnTwoWheelPid(Robot &robot)
    : TurnTwoWheelHandler(robot)
    {
    }
    void TurnTwoWheelPid::turn_signed_degrees(const int speed, const int degrees, const int sign)
    {
        const int ERROR_MARGIN = 1;
        const int target_angle = get_target_angle(degrees, sign);

        MotorControl::PIDController pid(50.0, 5.0, 0.5, target_angle);
        while (true)
        {
            const int gyro_diff = get_gyro_diff(target_angle, sign);
            if(gyro_diff < ERROR_MARGIN)
            {
                _robot.StopBothMotors();
                break;
            }
            const int speed = static_cast<int>(pid.GetCorrection(static_cast<double>(gyro_diff))) * sign;
            _robot.RunBothMotors(speed, -speed);
        }
        _robot.waitUntilNotMoving2();        
    }
}
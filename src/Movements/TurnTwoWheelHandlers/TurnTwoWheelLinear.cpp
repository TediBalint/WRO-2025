#include "TurnTwoWheelLinear.h"
#include <cmath>
#include "Math/Functions/LinearFunction.h"
#include "EV3Fast/Funcs.h"

namespace robot
{
    TurnTwoWheelLinear::TurnTwoWheelLinear(Robot &robot)
    : TurnTwoWheelHandler(robot)
    {
    }
    void TurnTwoWheelLinear::turn_signed_degrees(const int speed, const int degrees, const int sign)
    {
        const int SLOWDOWNDEGREE = std::min(static_cast<int>(static_cast<double>(degrees) / 3.0 * 2.85), 55);
        const int MIN_SPEED = 45;
        const int ERROR_MARGIN = 1;
        const double MOTOR_KP = 1.4;
        const int target_angle = get_target_angle(degrees, sign);
        

        while (get_gyro_diff(target_angle, sign) > SLOWDOWNDEGREE)
        {
            const int motor_diff = static_cast<int>(std::round(_robot.GetPositionDiffAngleAbs() * MOTOR_KP));
            _robot.RunBothMotors((speed + motor_diff) * sign, (speed - motor_diff) * -sign);
        }
        MathFunctions::LinearFunction func = MathFunctions::LinearFunction::From2PointsAbs(static_cast<double>(std::abs(get_gyro_diff(target_angle, sign))), 0.0, static_cast<double>(_robot.GetSpeedAbsAvg()), static_cast<double>(MIN_SPEED));
        while (true)
        {
            const int gyro_diff = get_gyro_diff(target_angle, sign);
            if(gyro_diff < ERROR_MARGIN)
            {
                break;
            }
            const double curr_speed = func.Func(static_cast<double>(gyro_diff));
            const double motor_diff = _robot.GetPositionDiffAngleAbs() * MOTOR_KP;
            _robot.RunBothMotors(static_cast<int>(curr_speed - motor_diff) * sign, static_cast<int>(curr_speed + motor_diff) * -sign);
        }
        
        if(std::abs(target_angle-_robot.gyroSensor.get_angle()) > 10)
        {
            turn_signed_degrees(speed, target_angle-_robot.gyroSensor.get_angle(), sign);
        }
    }
}
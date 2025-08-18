#include <cmath>
#include "TurnOneWheelLinearLeftRobot.h"
#include "Math/Functions/LinearFunction.h"
#include "EV3Fast/Stopwatch.h"
#include "EV3Fast/Sound.h"

namespace robot
{
    TurnOneWheelLinearLeftRobot::TurnOneWheelLinearLeftRobot(Robot &robot)
    : TurnOneWheelHandler(robot)
    {
    }

    void TurnOneWheelLinearLeftRobot::turn_degrees_signed(ev3fast::MediumMotor &motor, const int speed, const int degrees, const int speed_sign, const int motor_sign)
    {
        

        const int SLOWDOWNDEGREE = std::min(static_cast<int>(std::abs(static_cast<double>(degrees)) / 3.0 * 2.65), 30);
        const int MIN_SPEED = 55;
        const int ERROR_MARGIN = 1;
        const int target_angle = get_target_angle(degrees, speed_sign, motor_sign);

        ev3fast::Stopwatch t_sw;
        const double max_time = static_cast<double>(std::abs(degrees))/90.0 + 0.5;
        bool timed_out = false;
        t_sw.reset();
        t_sw.start();
        motor.run_forever(speed * speed_sign);
        while (get_gyro_diff(target_angle, speed_sign, motor_sign) > SLOWDOWNDEGREE)
        {
            if(t_sw.elapsedSeconds() > max_time)
            {
                motor.stop();
                timed_out = true;
                break;
            } 
        }
        MathFunctions::LinearFunction func = MathFunctions::LinearFunction::From2PointsAbs(static_cast<double>(std::abs(target_angle - _robot.gyroSensor.get_angle())), 0.0, static_cast<double>(motor.get_speed()), static_cast<double>(MIN_SPEED));
        while (true)
        {
            const int gyro_diff = get_gyro_diff(target_angle, speed_sign, motor_sign);
            if(gyro_diff < ERROR_MARGIN || t_sw.elapsedSeconds() > max_time)
            {
                motor.stop();
                if(t_sw.elapsedSeconds() > max_time) timed_out = true;
                break;
            }
            motor.run_forever(static_cast<int>(func.Func(static_cast<double>(std::abs(gyro_diff))) * speed_sign));
        }
        if(!timed_out)
        {
            motor.wait_until_not_moving2();        
        }
        else if(std::abs(target_angle-_robot.gyroSensor.get_angle()) > 10)
        {
            ev3fast::Sound::beep();
            turn_degrees_signed(motor, speed, target_angle-_robot.gyroSensor.get_angle(), speed_sign, motor_sign);
        }
        
        
    }
}
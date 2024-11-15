#include "TurnTwoWheelTester.h"
#include "Math/Random.h"
#include "Robot/RobotData.h"

namespace robot
{
    TurnTwoWheelTester::TurnTwoWheelTester(Robot &robot)
    : MovementTester(robot)
    {
    }
    void TurnTwoWheelTester::TestRandomAngles(const int speed, const int test_amount, const int interval_start, const int interval_end)
    {
        for(int i = 0; i < test_amount; i++)
        {
            const int turn_amount = MathFunctions::Random::GetInstance().GetInt(interval_start, interval_end);
        }
        finalize_test();
    }
    void TurnTwoWheelTester::TestConstAngle(const int speed, const int angle, const int test_amount)
    {
        for(int i = 0; i < test_amount; i++)
        {
            test_angle(speed, angle);
        }
        finalize_test();
    }
    void TurnTwoWheelTester::test_movement(const int speed)
    {
        for(int i = 10; i <= 100; i+=5)
        {
            test_angle(speed, i);
            test_angle(speed, -i);
        }
    }
    void TurnTwoWheelTester::test_angle(const int speed, const int angle)
    {
        RobotData target_angle(_robot.gyroSensor.get_angle() + angle, angle * ev3fast::MediumMotor::_DEGREE_TO_CM, 0);
        if(angle < 0)
        {
            _robot.TurnLeft(speed, -angle);
        }
        else if(angle > 0)
        {
            _robot.TurnRight(speed, angle);
        }
        else
        {
            fprintf(stderr, "WARNING: Turn angle in TurnTwoWheelTester.cpp/test_angle is 0");
        }
        _movement_test_data.AddCurrentData(_robot, target_angle);
        _robot.ResetPosition();
    }
}
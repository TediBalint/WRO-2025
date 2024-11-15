#include "ForwardTester.h"
#include "Robot/RobotData.h"
#include "Math/Random.h"

namespace robot
{
    robot::ForwardTester::ForwardTester(Robot &robot)
    : MovementTester(robot)
    {
    }
    void ForwardTester::TestConstDistance(const int speed, const double distance_cm, const int test_amount)
    {
        for(int i = 0; i < test_amount; i++)
        {
            test_forward_cm(speed, distance_cm);
            test_forward_cm(speed, -distance_cm);
        }
        finalize_test();
    }
    void ForwardTester::TestRandomDistances(const int speed, const double distance_cm, const int test_amount, const double interval_start, const double interval_end)
    {
        for(int i = 0; i < test_amount; i++)
        {
            double distance_amount = MathFunctions::Random::GetInstance().GetDouble(interval_start, interval_end);
            test_forward_cm(speed, distance_amount);
            test_forward_cm(speed, -distance_amount);
        }
        finalize_test();
    }
    void ForwardTester::test_movement(const int speed)
    {
        for(double i = 5.0; i <= 30.0; i+=1.5)
        {
            test_forward_cm(speed, i);
            test_forward_cm(speed, -i);
        }
    }
    void ForwardTester::test_forward_cm(const int speed, const double distance_cm, const int angle_offset)
    {
        RobotData target_angle(_robot.gyroSensor.get_angle() + angle_offset, distance_cm * ev3fast::MediumMotor::_ANGLE_TO_CM, 0);
        _robot.ForwardCm(speed, distance_cm, true, angle_offset);
        _movement_test_data.AddCurrentData(_robot ,target_angle);
        _robot.ResetPosition();
    }
}

#include "TurnOneWheelTester.h"
#include "Math/Random.h"
#include "Robot/RobotData.h"

namespace robot
{
    TurnOneWheelTester::TurnOneWheelTester(Robot &robot)
    : MovementTester(robot)
    {
    }

    void TurnOneWheelTester::TestRandomAngles(const int speed, const int test_amount, const int motor, const int interval_start, const int interval_end)
    {
        for(int i = 0; i < test_amount; i++)
        {
            const int turn_amount = MathFunctions::Random::GetInstance().GetInt(interval_start, interval_end);
            test_angle(speed, turn_amount, motor);
        }
        finalize_test();
    }
    void TurnOneWheelTester::TestConstAngle(const int speed, const int angle, const int test_amount, const int motor)
    {
        for(int i = 0; i < test_amount; i++)
        {
            test_angle(speed, angle, motor);
        }
        finalize_test();
    }
    void TurnOneWheelTester::test_angle(const int speed, const int angle, const int motor)
    {
        switch (motor)
        {
            if(angle == 0)
            {
                fprintf(stderr, "WARNING: Turn angle in TurnOneWheelTester.cpp/test_angle is 0");
                return;
            }
            case 0:
                test_left_turn(speed, angle);
                break;
            case 1:
                test_right_turn(speed, angle);
                break;
            case 2:
                test_left_turn(speed, angle);
                test_right_turn(speed, angle);
                break;
            default:
                fprintf(stderr, "WARNING: TestAngle in TurnOneWheelTester.cpp called with wrong motor");
                break;
        }
    }
    void TurnOneWheelTester::test_movement(const int speed)
    {
        for(int i = 10; i <= 100; i+= 5)
        {
            test_angle(speed, i, 2);
        }
    }
    void TurnOneWheelTester::test_left_turn(const int speed, const int turn_amount)
    {
        RobotData target_angle(_robot.gyroSensor.get_angle() + turn_amount, turn_amount * ev3fast::MediumMotor::_DEGREE_TO_CM, 0);
        _robot.TurnLeftOneWheel(speed, turn_amount);
        _movement_test_data.AddCurrentData(_robot, target_angle);
        _robot.ResetPosition();
    }
    void TurnOneWheelTester::test_right_turn(const int speed, const int turn_amount)
    {
        // const int turn_amount = MathFunctions::Random::GetInstance().GetInt(20, 90);
        RobotData target_angle(_robot.gyroSensor.get_angle() - turn_amount, 0, turn_amount * ev3fast::MediumMotor::_DEGREE_TO_CM);
        _robot.TurnRightOneWheel(speed, turn_amount);
        _movement_test_data.AddCurrentData(_robot, target_angle);
        _robot.ResetPosition();
    }
    


}
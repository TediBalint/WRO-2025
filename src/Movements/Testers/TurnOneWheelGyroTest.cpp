#include "TurnOneWheelGyroTest.h"
#include "Math/Random.h"
#include "Robot/RobotData.h"

namespace robot
{
    TurnOneWheelGyroTest::TurnOneWheelGyroTest(Robot &robot)
    : MovementTester(robot)
    {
    }
    void TurnOneWheelGyroTest::test_movement(const int speed)
    {
        test_left_turn(speed);
        test_right_turn(speed);
    }
    void TurnOneWheelGyroTest::test_left_turn(const int speed)
    {
        const int turn_amount = MathFunctions::Random::GetInstance().GetInt(20, 90);
        RobotData target_angle(_robot.gyroSensor.get_angle() + turn_amount * (turn_amount / abs(turn_amount)), turn_amount * ev3fast::MediumMotor::_DEGREE_TO_CM, 0);
        _robot.TurnLeftOneWheel(speed, turn_amount);
        _movement_test_data.AddCurrentData(_robot, target_angle);
        _robot.ResetPosition();
    }
    void TurnOneWheelGyroTest::test_right_turn(const int speed)
    {
        const int turn_amount = MathFunctions::Random::GetInstance().GetInt(20, 90);
        RobotData target_angle(_robot.gyroSensor.get_angle() - turn_amount * (turn_amount / abs(turn_amount)), 0, turn_amount * ev3fast::MediumMotor::_DEGREE_TO_CM);
        _robot.TurnRightOneWheel(speed, turn_amount);
        _movement_test_data.AddCurrentData(_robot, target_angle);
        _robot.ResetPosition();
    }
}
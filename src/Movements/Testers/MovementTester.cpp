#include "MovementTester.h"

namespace robot
{
    const std::string MovementTester::_HEADER_LINE = "Target_Gyro_Angle;Target_Left_Position;Target_Right_Position;Gyro_Angle;_Left_Position;Right_Position";

    MovementTester::MovementTester(Robot &robot)
    : _robot(robot)
    {
    }
    void MovementTester::Test(const int amount, const int speed)
    {
        _robot.DebugText(_HEADER_LINE);
        for (int i = 0; i < amount; i++)
        {
            test_movement(speed);
        }
        finalize_test();
    }
    void MovementTester::finalize_test()
    {
        _movement_test_data.Debug(_robot);
    }
}
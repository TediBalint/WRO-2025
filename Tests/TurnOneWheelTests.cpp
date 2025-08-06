#include "Robot/Robot.h"
#include "EV3Fast/Funcs.h"
#include "Movements/Testers/TurnOneWheelTester.h"
#include "Movements/TurnOneWheelHandlers/TurnOneWheelLinearRightRobot.h"

using namespace std;
using namespace ev3fast;
using namespace robot;

// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tests/TurnOneWheelTests.cpp -I./src -I./Fonts -lpthread


class TurnOneWheelTests
{
    public:
        TurnOneWheelTests()
        : robot(OUTPUT_B, OUTPUT_C, INPUT_2, INPUT_1, INPUT_4, INPUT_3), tester(robot)
        {
        }
        void TestTurnOneWheelLinearRightRobot()
        {
            robot.SetTurnOneWheelHandler<TurnOneWheelLinearRightRobot>();
            robot.TurnRightOneWheel(1000, 90);
            // tester.Test(1, 1000);
            // tester.TestConstAngle(1000, 135, 5, ev3fast::MediumMotor::_RIGHT_MOTOR_SIGN);
        }

    private:
        Robot robot;
        TurnOneWheelTester tester;
};

int main()
{
    TurnOneWheelTests test;
    test.TestTurnOneWheelLinear();

    return 0;
}

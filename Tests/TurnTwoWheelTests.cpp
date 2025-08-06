#include "Robot/Robot.h"
#include "EV3Fast/Funcs.h"
#include "Movements/TurnTwoWheelHandlers/TurnTwoWheelLinearRightRobot.h"
#include "Movements/TurnTwoWheelHandlers/TurnTwoWheelPid.h"
#include "Movements/Testers/TurnTwoWheelTester.h"

using namespace std;
using namespace robot;
using namespace ev3fast;


// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tests/TurnTwoWheelTests.cpp -I./src -I./Fonts -lpthread

class TurnTwoWheelTests
{
    public:
        TurnTwoWheelTests()
        : robot(OUTPUT_B, OUTPUT_C, INPUT_2, INPUT_1, INPUT_4), tester(robot)
        {
        }
        void TestTurnTwoWheelLinearRightRobot()
        {
            robot.SetTurnTwoWheelHandler<TurnTwoWheelLinearRightRobot>();
            // tester.Test(1, 1000);
            tester.TestConstAngle(800, 90, 10);
        }
        void TestTurnTwoWheelPid()
        {
            robot.SetTurnTwoWheelHandler<TurnTwoWheelPid>();
            tester.Test(1, 1000);
        }
    
    private:    
        Robot robot;
        TurnTwoWheelTester tester;
};

int main()
{
    TurnTwoWheelTests test;
    test.TestTurnTwoWheelLinear();
    return 0;
}
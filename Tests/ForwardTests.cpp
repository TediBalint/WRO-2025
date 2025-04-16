#include "Robot/Robot.h"
#include "Movements/Testers/ForwardTester.h"
#include "Movements/ForwardHandlers/ForwardLinearControl.h"
#include "Movements/ForwardHandlers/ForwardPidControl.h"
#include "Movements/ForwardHandlers/ForwardLagrangeInterpolationControl.h"

using namespace std;
using namespace ev3fast;
using namespace robot;

// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tests/ForwardTests.cpp -I./src -I./Fonts -lpthread

class ForwardTests
{
    public:
        ForwardTests()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D, INPUT_2, INPUT_1, INPUT_4), tester(robot)
        {
        }
        void TestForwardLinearControl()
        {
            robot.SetForwardHandler<ForwardLinearControl>(); // talan ez a legjobb
            tester.Test(1, 800);
        }
        void TestForwardPIDControl()
        {
            robot.SetForwardHandler<ForwardPIDControl>(); // nincs optimalizalva 
            tester.Test(1, 1000);
        }
        void TestForwardLagrangeInterpolationControl() // szar maga az otlet is
        {
            robot.SetForwardHandler<ForwardLagrangeInterpolationControl>();
            tester.TestConstDistance(1000, 30.0, 5);
        }
        void ForwardColorTest()
        {
            robot.GoUntilColor(200, robot.leftColorSensor, Color::White);
        }
    private:
        Robot robot;
        ForwardTester tester;
};

int main()
{
    while (true)
    {
        
    }
    
    // ForwardTests test;
    // test.ForwardColorTest();
    return 0;
}
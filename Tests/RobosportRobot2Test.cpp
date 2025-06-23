#include "Robot/RobosportRobot2.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Sound.h"
#include <thread>
#include <iostream>
#include <cmath>
#include "Movements/ForwardHandlers/ForwardLinearControl.h"

using namespace std;
using namespace ev3fast;
using namespace robot;

// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tests/RobosportRobot2Test.cpp -I./src -I./Fonts -lpthread

class RobosportRobot2Test
{
    public:
        RobosportRobot2Test()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_D, "", "", INPUT_4, INPUT_3)
        {}

        void LifterTest()
        {
            robot.lifterMotor.run_forever(-500);
            sleep(2.5);
        }
    private:
        RobosportRobot2 robot;
};

int main()
{
    RobosportRobot2Test test;
    test.LifterTest();
    return 0; 
}
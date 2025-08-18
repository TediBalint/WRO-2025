#include "Robot/RobosportLeftRobot.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Sound.h"
#include "EV3Fast/Devices/Motors/Largemotor.h"
#include <thread>
#include <iostream>
#include <cmath>
#include "Movements/ForwardHandlers/ForwardLinearControl.h"

using namespace std;
using namespace ev3fast;
using namespace robot;

// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") RobosportRuns/LeftRobotTests.cpp -I./src -I./Fonts -lpthread

class LeftRobotTests
{
    public:
        LeftRobotTests()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_D, "", "", INPUT_4, "")
        {
            robot.lifterMotor.reset_position();
            robot.lifterMotor.set_polarity(LargeMotor::POLARITY_INVERSED);
        }
        void BallThrowTest()
        {
            robot.ForwardCm(_STRAIGHT_SPEED, -10);
            robot.Down();
            robot.RunBothMotorsTimed2(1000, 600);
            robot.Lift();
            robot.Down();
            // robot.ForwardCm(_STRAIGHT_SPEED, 3);
        }
        void LiftCheck()
        {
            robot.lifterMotor.stop(LargeMotor::STOP_ACTION_COAST);
            while(true)
            {
                sleep(0.5);
                robot.lifterMotor.run_forever(50);
                cerr << robot.lifterMotor.get_position_angle() << "\n";
            }
        }
        void LifterTest()
        {
            robot.lifterMotor.run_forever(500);
            sleep(10);
        }
        void LiftFalseTest()
        {
            robot.Lift(false);
            robot.ForwardCm(1000, 24);
        }
    private:
        constexpr static int _COLOR_SPEED = 300;
        constexpr static int _STRAIGHT_SPEED = 1000;
        constexpr static int _SLOW_STRAIGHT_SPEED = 600;
        constexpr static int _SLOWEST_STRAIGHT_SPEED = 400;
        
        constexpr static int _TURN_SPEED = 800;
        constexpr static int _TURN_ONE_SPEED = 800;
        constexpr static int _SLOW_TURN_SPEED = 500;
        

        RobosportLeftRobot robot;
};

int main()
{
    LeftRobotTests test;
    return 0; 
}
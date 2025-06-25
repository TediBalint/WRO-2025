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
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_D, "", "", INPUT_4, "")
        {
            robot.lifterMotor.reset();
            robot.lifterMotor.set_polarity(LargeMotor::POLARITY_INVERSED);
        }
        void FullTest()
        {
            Start();
            FirstPart();
            SecondLoop();
            ThirdLoop();
        }
        void LifterTest()
        {
            robot.lifterMotor.run_to_abs_pos(500, 300);
        }
    private:
        void Start()
        {
            Sound::beep();
            robot.ButtonPress();
        }
        void FirstPart()
        {
            robot.ForwardCm(straight_speed, 82.0, false);
            robot.Deceleration(straight_speed, slow_speed, 20.0, 0);
            robot.Lift();
            robot.Down();
            robot.ForwardCm(300, 5);
            robot.ForwardCm(straight_speed, -80.0);
            robot.TurnRightOneWheel(turn_one_speed, 90);
            robot.ForwardCm(slow_speed, 4.5);
            robot.TurnLeftOneWheel(turn_one_speed, 90);
            robot.ForwardCm(straight_speed, 50.0, false);
            robot.Deceleration(straight_speed, slow_speed, 20.0, 0);
            robot.Lift();
            robot.Down();
        }
        void SecondLoop()
        {
            robot.ForwardCm(slow_speed, -20.0);
            robot.TurnLeftOneWheel(turn_one_speed, 90);
            robot.Lift();
            robot.ForwardCm(slow_speed, 10.0);
            robot.TurnLeftOneWheel(turn_one_speed, 90);
            robot.ForwardCm(straight_speed, 35, false);
            robot.Deceleration(straight_speed, 300, 15, robot.gyroSensor.get_angle(), false);
            robot.Down(false);
            robot.Deceleration(300, 60, 5, robot.gyroSensor.get_angle());
            robot.TurnLeftOneWheel(turn_one_speed, 155);
            robot.Lift();
            robot.ForwardCm(straight_speed, 118);
            robot.ForwardCm(straight_speed, -15);
            robot.Down(false);
            robot.RunBothMotorsTimed(1000, 1000);
            robot.Lift();
            robot.Down();

            // robot.ForwardCm(straight_speed, 90);
            // robot.ForwardCm(slow_speed, -6);
            // robot.Down();
            // robot.Down();
        }
        void ThirdLoop()
        {
            robot.ForwardCm(slow_speed, -20.0);
            robot.TurnLeftOneWheel(turn_one_speed, 90);
            robot.Lift();
            robot.ForwardCm(straight_speed, 16.0);
            robot.TurnLeftOneWheel(turn_one_speed, 90);
            robot.ForwardCm(straight_speed, 40, false);
            robot.Deceleration(straight_speed, 300, 15, robot.gyroSensor.get_angle(), false);
            robot.Down(false);
            robot.Deceleration(300, 60, 5, robot.gyroSensor.get_angle());
            robot.TurnLeftOneWheel(turn_speed, 90);
            robot.Lift(false);
            robot.ForwardCm(straight_speed, 110);
            robot.Down();
            robot.ForwardCm(straight_speed, -72);
            robot.TurnLeftOneWheel(turn_one_speed, 90);
            robot.Lift();
            robot.ForwardCm(straight_speed, 100);
            robot.ForwardCm(straight_speed, -15);
            robot.Down();
            robot.RunBothMotorsTimed(1000, 1000);
            robot.Lift();
        }

        constexpr static int straight_speed = 1000;
        constexpr static int turn_speed = 800;
        constexpr static int turn_one_speed = 800;
        constexpr static int slow_turn_speed = 500;
        constexpr static int slow_speed = 600;
        constexpr static int slowest_speed = 400;
        constexpr static int color_speed = 300;


        RobosportRobot2 robot;
};

int main()
{
    RobosportRobot2Test test;
    test.FullTest();
    return 0; 
}
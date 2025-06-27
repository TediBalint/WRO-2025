#include "Robot/RobosportRobot2.h"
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

// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tests/RobosportRobot2Test.cpp -I./src -I./Fonts -lpthread

class RobosportRobot2Test
{
    public:
        RobosportRobot2Test()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_D, "", "", INPUT_4, "")
        {
            robot.lifterMotor.reset_position();
            robot.lifterMotor.set_polarity(LargeMotor::POLARITY_INVERSED);
        }
        void FullTest()
        {
            Start();
            FirstPart();
            while(true)
            {
                SecondLoop();
                ThirdLoop();
            }
        }
        void FullRunAgaintsGreen()
        {
            Start();
            AgaintsGreen();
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
        void Start()
        {
            Sound::beep();
            robot.ButtonPress();
        }
        void FirstPart()
        {
            robot.ForwardCm(900, 82.0, false);
            robot.Deceleration(900, _SLOW_SPEED, 20.0, 0);
            robot.Lift();
            robot.Down();
            robot.ForwardCm(400, 5);
            robot.ForwardCm(_STRAIGHT_SPEED, -80.0);
            robot.TurnRightOneWheel(_TURN_ONE_SPEED, 90);
            robot.ForwardCm(_SLOW_SPEED, 3.5);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 85);
            robot.ForwardCm(800, 50.0, false);
            robot.Deceleration(800, _SLOW_SPEED, 20.0, 0);
            robot.Lift();
            robot.Down();
        }
        void AgaintsGreen()
        {
            FirstPart();
            robot.Lift();
        }
        void SecondLoop()
        {
            robot.ForwardCm(_SLOW_SPEED, -12.0);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.Lift();
            robot.ForwardCm(_SLOW_SPEED, 4.0);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.ForwardCm(_STRAIGHT_SPEED, 42, false);
            robot.Deceleration(_STRAIGHT_SPEED, 300, 15, robot.gyroSensor.get_angle(), false);
            robot.Down(false);
            robot.Deceleration(300, 60, 5, robot.gyroSensor.get_angle());
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 168);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 118);
            BallThrow();
            // BallThrow();
            // robot.ForwardCm(_STRAIGHT_SPEED, 90);
            // robot.ForwardCm(_SLOW_SPEED, -6);
            // robot.Down();
            // robot.Down();
        }
        void ThirdLoop()
        {
            robot.ForwardCm(_STRAIGHT_SPEED, -12);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 35);
            robot.Down();
            robot.TurnLeftOneWheel(_TURN_SPEED, -90);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 10);
            BallThrow();
            robot.ForwardCm(_STRAIGHT_SPEED, -10);
            robot.rightMotor.run_timed(1000, -800);
            sleep(0.2);
            robot.rightMotor.wait_until_not_moving2();
            robot.TurnRight(_TURN_SPEED, 90);
            // robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 47.5, false);
            robot.Deceleration(_STRAIGHT_SPEED, 300, 15, robot.gyroSensor.get_angle(), false);
            robot.Down(false);
            robot.Deceleration(300, 60, 5, robot.gyroSensor.get_angle());
            robot.TurnToNextLeftAngleWithRightWheel(_TURN_ONE_SPEED, 90);
            // robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 110);
            robot.Down(false);
            robot.ForwardCm(_STRAIGHT_SPEED, -70);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 100);
            BallThrow();
            // BallThrow();
        }

        

        void BallThrow()
        {
            robot.ForwardCm(_STRAIGHT_SPEED, -10);
            robot.Down();
            robot.RunBothMotorsTimed2(1000, 600);
            robot.Lift();
            robot.Down();
            // robot.ForwardCm(_STRAIGHT_SPEED, 3);
        }

        constexpr static int _STRAIGHT_SPEED = 1000;
        constexpr static int _TURN_SPEED = 800;
        constexpr static int _TURN_ONE_SPEED = 800;
        constexpr static int _SLOW_TURN_SPEED = 500;
        constexpr static int _SLOW_SPEED = 600;
        constexpr static int _SLOWEST_SPEED = 400;
        constexpr static int _COLOR_SPEED = 300;

        RobosportRobot2 robot;
};

int main()
{
    RobosportRobot2Test test;
    test.FullTest();
    return 0; 
}
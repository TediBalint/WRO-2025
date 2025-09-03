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

// main strat:
// arm-linux-gnueabi-g++ -Wno-psabi -o leftmain $(find src -name "*.cpp") RobosportRuns/LeftRobotRun.cpp -I./src -I./Fonts -lpthread
// block strat
// arm-linux-gnueabi-g++ -Wno-psabi -o leftblock $(find src -name "*.cpp") RobosportRuns/LeftRobotRun.cpp -I./src -I./Fonts -lpthread

class LeftRobotRun
{
    public:
        LeftRobotRun()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_D, "", "", INPUT_4, "")
        {
            robot.lifterMotor.reset_position();
            robot.lifterMotor.set_polarity(LargeMotor::POLARITY_INVERSED);
        }
        void FullRunSleep()
        {
            Start();
            sleep(5.0);
            ThrowFirst4();
            SecondPart();
            ThirdPart();
            SecondPart();
            ThirdPart();
            Ending();
        }
        void FullRun()
        {
            Start();
            ThrowFirst4();
            SecondPart();
            ThirdPartSleep();
            SecondPart();
            ThirdPart();
            Ending();
        }
        void BlockStrat(const double x_cord)
        {
            Start();
            ThrowFirst4();
            MoveToBlock(x_cord);
            BlockLoop();
        }
    private:
        void Start()
        {
            Sound::beep();
            robot.ButtonPress();
        }
        void MoveToBlock(const double x_cord)
        {
            robot.ForwardCm(_STRAIGHT_SPEED, -10.0);
            robot.TurnToNextAngleLeft(_TURN_SPEED, 90);
            robot.ForwardCm(_STRAIGHT_SPEED, 15, false);
            robot.RunBothMotorsTimed(_SLOW_STRAIGHT_SPEED, 1000);
            robot.ForwardCm(_STRAIGHT_SPEED, -x_cord);
            robot.TurnToNextAngleRight(_TURN_SPEED, 90);
            robot.RunBothMotorsTimed(_SLOW_STRAIGHT_SPEED, 1000);
            robot.Lift();
        }
        void BlockLoop()
        {
            while(true)
            {
                sleep(9);
                robot.RunBothMotorsTimed(-300, 300);
                robot.RunBothMotorsTimed(300, 1000);
            }
        }
        void ThrowFirst4()
        {
            robot.ForwardCm(900, 82.0, false);
            robot.Deceleration(900, _SLOW_STRAIGHT_SPEED, 20.0, 0);
            robot.Lift();
            robot.Down();
            robot.ForwardCm(400, 5);
            robot.ForwardCm(_STRAIGHT_SPEED, -80.0);
            robot.TurnRightOneWheel(_TURN_ONE_SPEED, 90);
            robot.ForwardCm(_SLOW_STRAIGHT_SPEED, 3.5);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 85);
            robot.ForwardCm(800, 65.0, false);
            robot.Deceleration(800, _SLOW_STRAIGHT_SPEED, 20.0, 0);
            robot.Lift();
            robot.Down();
        }
        void SecondPart()
        {
            robot.ForwardCm(_SLOW_STRAIGHT_SPEED, -12.0);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.Lift();
            robot.ForwardCm(_SLOW_STRAIGHT_SPEED, 4.0);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.ForwardCm(_STRAIGHT_SPEED, 42, false);
            robot.Down(false);
            robot.Deceleration(_STRAIGHT_SPEED, 300, 15, robot.gyroSensor.get_angle(), false);
            robot.Deceleration(300, 60, 5, robot.gyroSensor.get_angle());
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 168);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 118);
            BallThrow();
            // BallThrow();
            // robot.ForwardCm(_STRAIGHT_SPEED, 90);
            // robot.ForwardCm(_SLOW_STRAIGHT_SPEED, -6);
            // robot.Down();
            // robot.Down();
        }
        void ThirdPartSleep()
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
            robot.ForwardCm(_STRAIGHT_SPEED, 52.5, false);
            robot.Deceleration(_STRAIGHT_SPEED, 300, 15, robot.gyroSensor.get_angle(), false);
            robot.Down(false);
            robot.Deceleration(300, 60, 5, robot.gyroSensor.get_angle());
            robot.TurnToNextLeftAngleWithRightWheel(_TURN_ONE_SPEED, 90);
            sleep(5);
            // robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 110);
            robot.Down(false);
            robot.ForwardCm(_STRAIGHT_SPEED, -71);
            robot.RunLiftForTime(-300, 300);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 100);
            
            BallThrow();
        }
        void ThirdPart()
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
            robot.ForwardCm(_STRAIGHT_SPEED, 52.5, false);
            robot.Deceleration(_STRAIGHT_SPEED, 300, 15, robot.gyroSensor.get_angle(), false);
            robot.Down(false);
            robot.Deceleration(300, 60, 5, robot.gyroSensor.get_angle());
            robot.TurnToNextLeftAngleWithRightWheel(_TURN_ONE_SPEED, 90);
            // robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 110);
            robot.Down(false);
            robot.ForwardCm(_STRAIGHT_SPEED, -71);
            robot.RunLiftForTime(-300, 300);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 100);
            BallThrow();
            BallThrow();
        }
        
        void Ending()
        {
            robot.ForwardCm(_STRAIGHT_SPEED, -11.5);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 90);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 35);
            robot.Down();
            robot.TurnLeftOneWheel(_TURN_SPEED, -90);
            robot.Lift();
            robot.ForwardCm(_STRAIGHT_SPEED, 10);
            BallThrow();
            BallThrow();
        }
        void BallThrow()
        {
            robot.ForwardCm(_STRAIGHT_SPEED, -10);
            robot.Down();
            robot.RunBothMotorsTimed2(_STRAIGHT_SPEED, 600);
            robot.Lift();
            robot.Down();
            // robot.ForwardCm(_STRAIGHT_SPEED, 3);
        }

        constexpr static int _STRAIGHT_SPEED = 1000;
        constexpr static int _SLOW_STRAIGHT_SPEED = 600;
        constexpr static int _SLOWEST_STRAIGHT_SPEED = 400;
        constexpr static int _COLOR_SPEED = 300;

        constexpr static int _TURN_SPEED = 800;
        constexpr static int _TURN_ONE_SPEED = 800;
        constexpr static int _SLOW_TURN_SPEED = 500;

        RobosportLeftRobot robot;
};
int main()
{
    LeftRobotRun test;
    test.FullRun();
    // test.FullRunSleep();
    // test.BlockStrat(40);
    return 0; 
}
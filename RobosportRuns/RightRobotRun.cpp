#include "Robot/RobosportRightRobot.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Sound.h"
#include <thread>
#include <iostream>
#include <cmath>
#include "Movements/ForwardHandlers/ForwardLinearControl.h"

using namespace std;
using namespace ev3fast;
using namespace robot;

// main strat:
// arm-linux-gnueabi-g++ -Wno-psabi -o rightmain $(find src -name "*.cpp") RobosportRuns/RightRobotRun.cpp -I./src -I./Fonts -lpthread
// block strat:
// arm-linux-gnueabi-g++ -Wno-psabi -o rightblock $(find src -name "*.cpp") RobosportRuns/RightRobotRun.cpp -I./src -I./Fonts -lpthread

class RightRobotRun
{
    public:
        RightRobotRun()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D, INPUT_4, INPUT_2, INPUT_3)
        {
        }
        void calib()
        {
            // robot.CalibrateGyroSign();
            robot.rearColorSensor.calibrate_colors();
        }
        void FullRun()
        {
            thread t = Start();
            ThrowFirst4();
            FirstLoop();
            SecondLoop();
            ThirdLoop();
            t.join();
        }
        void ColorTest()
        {
            while (true)
            {
                sleep(0.5);
                robot.rearColorSensor.print_rgb();
            }
            
        }
        void FullBlockStrat(const double x_cord)
        {
            thread t = Start();
            ThrowFirst4();
            MoveToBlock(x_cord);
            BlockLoop();
            t.join();
        }
        void GoBack(const double dist = -29.0)
        {
            robot.ForwardCmRoundAngle(_STRAIGHT_SPEED, dist, false);
            robot.DecelerationRoundAngle(_STRAIGHT_SPEED, _COLOR_SPEED, -16.0, false);
            robot.RunBothMotorsTimed(-_COLOR_SPEED, 800);
            const int _mod = (robot.gyroSensor.get_angle() % 360 + 360) % 360;
            const int offset = 10;
            if(_mod > offset && _mod < 90)
            {
                robot.TurnLeft(_TURN_SPEED, _mod);
            }
            if(_mod < 360-offset && _mod > 270)
            {
                robot.TurnRight(_TURN_SPEED, 360-_mod);
            }
        }
        void GoForward(const double dist = 35.0)
        {
            robot.ForwardCmRoundAngle(_STRAIGHT_SPEED, dist, false);
            robot.DecelerationRoundAngle(_STRAIGHT_SPEED, _COLOR_SPEED, 16.0, false);
            robot.ForwardUntilColorOrCm(_COLOR_SPEED, 10, robot.rearColorSensor, Color::Black);
        }

    private:
        void BlockLoop()
        {
            while (true)
            {
                sleep(9.0);
                robot.ForwardCm(_STRAIGHT_SPEED, -5);
                robot.ForwardCm(_STRAIGHT_SPEED, 5);
            }
        }
        void MoveToBlock(const double x_cord)
        {
            robot.TurnToNextAngleLeft(_TURN_SPEED, 90);
            robot.RunBothMotorsTimed(-_SLOW_STRAIGHT_SPEED, 1000);
            robot.ForwardCm(_STRAIGHT_SPEED, x_cord);
            robot.TurnToNextAngleRight(_TURN_SPEED, 90);
            robot.ForwardCm(_STRAIGHT_SPEED, 10);
        }
        void ResetGyro()
        {
            if(abs(robot.gyroSensor.get_angle()) < 5) robot.gyroSensor.calibrate_angle_and_rate();
        }
        thread Start()
        {
            Sound::beep();
            robot.touchSensor.TouchStart();
            robot.StartMotors();
            return thread([&]()
            {
                robot.UtilityControl();
            });
        }
        
        void ThrowFirst4()
        {
            GoForward();
            robot.TurnRightOneWheel(_TURN_SPEED, -20);
            GoBack();
            robot.TurnRightOneWheel(_TURN_SPEED, 50);
            robot.ForwardCm(_STRAIGHT_SPEED, 12);
            robot.TurnLeftOneWheel(_TURN_SPEED, 50);
            GoForward(21);
        }
        
        void AgaintsBlitz()
        {
            if(abs(robot.gyroSensor.get_angle()) > 10) robot.TurnRightOneWheel(_TURN_SPEED, abs(robot.gyroSensor.get_angle())-5);
            robot.ForwardCmToAngle(600, -12.0, 0);
            
            GoBack(-25.0);
        
            robot.ForwardCmToAngle(600, 10.0, 0);
            robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_AMOUNT);
            GoForward();

            GoBack();
            robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_AMOUNT);
            GoForward();
            sleep(120);
        }
        void FirstLoop()
        {
            if(abs(robot.gyroSensor.get_angle()) > 10) robot.TurnRightOneWheel(_TURN_SPEED, abs(robot.gyroSensor.get_angle())-5);
            robot.ForwardCmToAngle(600, -12.0, 0);
            GoBack(-25.0);
            for(int i = 0; i < 2; i++)
            {
                robot.ForwardCmToAngle(600, 10.0, 0);
                robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_AMOUNT);
                GoForward();
                robot.TurnLeftOneWheel(_TURN_SPEED, -_TURN_AMOUNT);
                GoBack();
            }
            robot.ForwardCmToAngle(600, 30.0, 0);
            robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_AMOUNT);
            robot.ForwardCm(_TURN_SPEED, 30, false);

            robot.ForwardUntilColorOrCm(_COLOR_SPEED, 30, robot.rearColorSensor, Color::Black);

            GoBack();
            robot.TurnRightOneWheel(_TURN_SPEED,  30);
            robot.TurnLeftOneWheel(_TURN_SPEED, 30);
            GoForward();
            robot.TurnRightOneWheel(_TURN_SPEED, -_TURN_AMOUNT);
            
            GoBack();
            robot.TurnRightOneWheel(_TURN_SPEED, _TURN_RIGHT_AMOUNT);
            GoForward();

            Sleep1Replace();
            robot.TurnRightOneWheel(_TURN_SPEED, -_TURN_AMOUNT);

            robot.ForwardCmRoundAngle(_STRAIGHT_SPEED, _BACKWARD_CARE_CM_AMOUNT);
            robot.TurnRightOneWheel(_TURN_SPEED, _TURN_RIGHT_AMOUNT);
            GoForward(_FORWARD_CARE_CM_AMOUNT);
        }
        
        void SecondLoop()
        {
            robot.ForwardCmRoundAngle(_STRAIGHT_SPEED, _BACKWARD_CARE_CM_AMOUNT);

            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 25);
            GoForward(_FORWARD_CARE_CM_AMOUNT);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, -25);
            GoBack();
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 80);
            robot.TurnRightOneWheel(_TURN_ONE_SPEED, 80);
            robot.ForwardCmRoundAngle(600, 30.0);
            robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_AMOUNT);
            robot.ForwardCm(_TURN_SPEED, 15, false);
            robot.ForwardUntilColorOrCm(_COLOR_SPEED, 20, robot.rearColorSensor, Color::Black);
            
            GoBack();
            robot.TurnRightOneWheel(_TURN_SPEED, _TURN_RIGHT_NORMAL);
            robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_RIGHT_NORMAL);
            GoForward();
            robot.TurnRightOneWheel(_TURN_SPEED, -_TURN_AMOUNT);
           
            GoBack();
            robot.TurnRightOneWheel(_TURN_SPEED, _TURN_RIGHT_AMOUNT);
            GoForward();

            Sleep2Replace();
            robot.TurnRightOneWheel(_TURN_SPEED, -_TURN_RIGHT_AMOUNT);
            
            GoBack();
            robot.TurnRightOneWheel(_TURN_SPEED, _TURN_RIGHT_AMOUNT);
            robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_RIGHT_AMOUNT);
            GoForward();
        }
        
        void ThirdLoop()
        {
            
            robot.ForwardCmRoundAngle(600, _BACKWARD_CARE_CM_AMOUNT);
           
            robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_RIGHT_NORMAL);
            robot.TurnRightOneWheel(_TURN_SPEED, _TURN_RIGHT_NORMAL);
            
            GoForward(_FORWARD_CARE_CM_AMOUNT);
            
            robot.ForwardCmRoundAngle(600, _BACKWARD_CARE_CM_AMOUNT);
            robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_AMOUNT);
            GoForward(_FORWARD_CARE_CM_AMOUNT);
            robot.TurnLeftOneWheel(_TURN_SPEED, -_TURN_AMOUNT);
            robot.ForwardCmRoundAngle(600, _BACKWARD_CARE_CM_AMOUNT);
            robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_AMOUNT);
            GoForward(_FORWARD_CARE_CM_AMOUNT);
            robot.TurnLeftOneWheel(_TURN_SPEED, -_TURN_AMOUNT);
            // robot.ForwardCmRoundAngle(600, -30.0);
            GoBack();
            
            robot.ForwardCmRoundAngle(600, 30.0);
            robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_AMOUNT);
            robot.ForwardCm(_TURN_SPEED, 30, false);

            robot.ForwardUntilColorOrCm(_COLOR_SPEED, 30, robot.rearColorSensor, Color::Black);

            GoBack();
            robot.TurnRightOneWheel(_TURN_SPEED, _TURN_RIGHT_NORMAL);
            robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_RIGHT_NORMAL);
            GoForward();
            robot.TurnRightOneWheel(_TURN_SPEED, -_TURN_AMOUNT);
           
            GoBack();
            robot.TurnRightOneWheel(_TURN_SPEED, _TURN_RIGHT_AMOUNT);
            GoForward();
            robot.TurnRightOneWheel(_TURN_SPEED, -_TURN_RIGHT_AMOUNT);
        
            GoBack();
            robot.TurnRightOneWheel(_TURN_SPEED, _TURN_RIGHT_AMOUNT);
            GoForward();
            robot.TurnRightOneWheel(_TURN_SPEED, -_TURN_RIGHT_AMOUNT);           

            GoBack();
            robot.TurnRightOneWheel(_TURN_SPEED, _TURN_RIGHT_AMOUNT);
            robot.TurnLeftOneWheel(_TURN_SPEED, _TURN_RIGHT_AMOUNT);
            GoForward();

        }
        void Sleep2Replace()
        {
            robot.TurnRight(_TURN_SPEED, 80);
            robot.ForwardCm(_STRAIGHT_SPEED, 18);
            robot.TurnRight(_TURN_ONE_SPEED, 78);
            robot.RunBothMotorsForCm(_STRAIGHT_SPEED, 30);
            robot.TurnRightOneWheel(_TURN_ONE_SPEED, 180);
            robot.ForwardCm(_STRAIGHT_SPEED, 30);
        }
        void Sleep1Replace()
        {
            robot.TurnLeft(_TURN_SPEED, 80);
            robot.ForwardCm(_STRAIGHT_SPEED, 18);
            robot.TurnLeft(_TURN_ONE_SPEED, 82);
            robot.RunBothMotorsForCm(_STRAIGHT_SPEED, 40);
            robot.TurnLeftOneWheel(_TURN_ONE_SPEED, 180);
            robot.ForwardCm(_STRAIGHT_SPEED, 35);
        }
        void startReset()
        {
            robot.RunBothMotorsTimed(-_COLOR_SPEED, 300);
            ResetGyro();
        }
        void AgaintsBlack()
        {
            Sound::beep();
            robot.touchSensor.TouchStart();
            // robot.ButtonPress();
            thread t([&]()
            {
                robot.UtilityControlAgaintsBlack();
            });

            GoForward();
            robot.TurnRightOneWheel(_TURN_SPEED, -20);
            GoBack();
            robot.TurnRightOneWheel(_TURN_SPEED, 50);
            robot.ForwardCm(_STRAIGHT_SPEED, 12);
            robot.TurnLeftOneWheel(_TURN_SPEED, 50);
            robot.ForwardCm(_STRAIGHT_SPEED, 30);
            robot.TurnLeftOneWheel(_TURN_SPEED, 75);
            robot.ForwardCm(_STRAIGHT_SPEED, 15);
            robot.TurnRightOneWheel(_TURN_SPEED, 30);
            robot.TurnLeftOneWheel(_TURN_SPEED, -45);
            Sound::beep();
            t.join();

        }

        RobosportRightRobot robot;

        constexpr static int _STRAIGHT_SPEED = 1000;
        constexpr static int _SLOW_STRAIGHT_SPEED = 600;
        constexpr static int _SLOWEST_STRAIGHT_SPEED = 400;
        constexpr static int _COLOR_SPEED = 300;
        
        constexpr static int _TURN_SPEED = 800;
        constexpr static int _TURN_ONE_SPEED = 800;
        constexpr static int _SLOW_TURN_SPEED = 500;

        constexpr static int _TURN_AMOUNT = 20;
        constexpr static int _TURN_RIGHT_AMOUNT = 25;
        constexpr static int _TURN_RIGHT_NORMAL = 30;
        constexpr static int _GYRO_TOLERANCE = 5;

        constexpr static double _BACKWARD_CARE_CM_AMOUNT = -33.0;
        constexpr static double _FORWARD_CARE_CM_AMOUNT = 15.0;

};

int main()
{
    sleep(5);
    RightRobotRun test;
    // test.FullBlockStrat(40);
    test.FullRun();
    // test.ColorTest();
    return 0; 
}
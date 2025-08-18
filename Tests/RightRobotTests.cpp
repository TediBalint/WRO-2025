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

// arm-linux-gnueabi-g++ -Wno-psabi -o rightrobottest $(find src -name "*.cpp") RobosportRuns/RightRobotTests.cpp -I./src -I./Fonts -lpthread

class RightRobotTests
{
    public:
        RightRobotTests()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D, INPUT_4, INPUT_2, CAMERA_1 ,INPUT_3)
        {
        }
        void calib()
        {
            // robot.CalibrateGyroSign();
            robot.rearColorSensor.calibrate_colors();
        }
        void MovementTest()
        {
            robot.ForwardCm(1000, 80, false);
            // robot.ForwardUntilColorOrCm(400, 5, robot.leftColorSensor, Color::Black);
            robot.utilMotor1.run_forever(1000);
            sleep(2);
            robot.utilMotor1.stop(MediumMotor::STOP_ACTION_COAST);
            robot.ForwardCm(600, -5);
            robot.TurnRightOneWheel(1000, 90);
            robot.TurnLeft(1000, 90);
            robot.ForwardCmRoundAngle(1000, -80, true, 90);
        }
        void moveTest()
        {
            GoForward();
            robot.ButtonPress();
            GoBack();
        }
        
        void startReset()
        {
            robot.RunBothMotorsTimed(-_COLOR_SPEED, 300);
            resetGyro();
        }

        void StallTest()
        {
            robot.StartMotors();
            while(true)
            {
                cerr << robot.utilMotor1.get_state() << "\n";
            }
        }
        void GoBackTest(const double dist = -30.0)
        {
            robot.ForwardCmToAngle(_STRAIGHT_SPEED, dist, 0, false);
            robot.Deceleration(_STRAIGHT_SPEED, _COLOR_SPEED, -16.0, 0, false);
            robot.RunBothMotorsTimed(-_COLOR_SPEED, 800);
        }
        void GoForwardTest(const double dist = 35.0)
        {
            robot.ForwardCmToAngle(_STRAIGHT_SPEED, dist, 0, false);
            robot.Deceleration(_STRAIGHT_SPEED, _COLOR_SPEED, 16.0, 0, false);
            robot.ForwardUntilColorOrCm(_COLOR_SPEED, 15, robot.rearColorSensor, Color::Black);
        }
        void ColorMeres()
        {
            while(true)
            {
                cerr << robot.rearColorSensor.is_color(Color::Black) << "  ";
                robot.rearColorSensor.print_rgb();
                sleep(1);
            }
        }
        void UntilColorTest()
        {
            robot.ForwardUntilColorOrCm(300, 50, robot.rearColorSensor, Color::Black);
        }
        void Touchtest()
        {
            while(true)
            {
                cerr << robot.touchSensor.isPressed() << "\n";
            }
        }
    private:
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

        int l_c = 0;
};

int main()
{
    RightRobotTests test;
    return 0; 
}
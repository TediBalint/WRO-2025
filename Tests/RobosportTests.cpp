#include "Robot/RobosportRobot.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Sound.h"
#include <thread>
#include <iostream>
#include <cmath>
#include "Movements/ForwardHandlers/ForwardLinearControl.h"

using namespace std;
using namespace ev3fast;
using namespace robot;

// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tests/RobosportTests.cpp -I./src -I./Fonts -lpthread

class RobosportTests
{
    public:
        RobosportTests()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D, INPUT_2, INPUT_1, INPUT_4, INPUT_3)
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
            robot.ForwardUntilColorOrCm(400, 5, robot.leftColorSensor, Color::Black);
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
        void FullRunTest()
        {
            Sound::beep();
            robot.ButtonPress();
            robot.StartMotors();
            thread t([&]()
            {
                robot.UtilityControl();
            });
            for(int i = 0; i < 2; i++)
            {
                GoForward();
                robot.TurnRightOneWheel(t_s, -20);
                GoBack();
                robot.TurnRightOneWheel(t_s, 20);
            }
            GoForward();
            
            while(true)
            {
               Loop();
            }
            t.join();
        }
        void Loop()
        {
            robot.ForwardCmRoundAngle(600, -12.0);
            robot.TurnLeftOneWheel(t_s, 30);
            robot.TurnRightOneWheel(t_s, 30);
            GoBack(-25.0);
            for(int i = 0; i < 3; i++)
            {
                robot.ForwardCmRoundAngle(600, 10);
                robot.TurnLeftOneWheel(t_s, 15);
                GoForward();
                robot.TurnLeftOneWheel(t_s, -15);
                GoBack();
            }
            // robot.gyroSensor.calibrate_angle_and_rate();
            robot.TurnRightOneWheel(t_s, 30);
            robot.TurnLeftOneWheel(t_s, 30);
            GoForward();
            robot.TurnRightOneWheel(t_s, -15);
            for(int i = 0; i < 3; i++)
            {
                GoBack();
                robot.TurnRightOneWheel(t_s, 15);
                GoForward();
                robot.TurnRightOneWheel(t_s, -15);
            }
        }
        void StallTest()
        {
            robot.StartMotors();
            while(true)
            {
                cerr << robot.utilMotor1.get_state() << "\n";
            }
        }
        void GoBack(const double dist = -33.0)
        {
            robot.ForwardCmRoundAngle(d_s, dist,  false);
            robot.Deceleration(d_s, c_s, -16.0, robot.gyroSensor.get_angle(), false);
            robot.RunBothMotorsTimed(-c_s, 800);
        }
        void GoForward(const double dist = 39.0)
        {
            robot.ForwardCmRoundAngle(d_s, dist, false);
            robot.Deceleration(d_s, c_s, 16.0, robot.gyroSensor.get_angle(), false);
            robot.GoUntilColor(c_s, robot.rearColorSensor, Color::Black);
        }

    private:
        RobosportRobot robot;
        const int d_s = 800;
        const int t_s = 600;
        const int c_s = 300;
        const int gyro_tol = 5;
};

int main()
{
    RobosportTests test;
    test.FullRunTest();
    return 0; 
}
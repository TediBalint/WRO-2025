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
        void startReset()
        {
            robot.RunBothMotorsTimed(-c_s, 300);
            resetGyro();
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
        void resetGyro()
        {
            if(abs(robot.gyroSensor.get_angle()) < 5) robot.gyroSensor.calibrate_angle_and_rate();
        }
        void Loop()
        {
            // robot.ForwardCmRoundAngle(600, -12.0);
            if(abs(robot.gyroSensor.get_angle()) > 15) robot.TurnRightOneWheel(t_s, abs(robot.gyroSensor.get_angle())-10);
            robot.ForwardCmToAngle(600, -12.0, 0);
            robot.TurnLeftOneWheel(t_s, t_r);
            robot.TurnRightOneWheel(t_s, t_r);
            GoBack(-25.0);
            for(int i = 0; i < 3; i++)
            {
                // robot.ForwardCmRoundAngle(600, 10);
                robot.ForwardCmToAngle(600, 10.0, 0);
                robot.TurnLeftOneWheel(t_s, t_c);
                GoForward();
                robot.TurnLeftOneWheel(t_s, -t_c);
                if(i == 2 && abs(robot.gyroSensor.get_angle()) > 15) robot.TurnLeftOneWheel(t_s, abs(robot.gyroSensor.get_angle())-10);
                GoBack();
            }
            // resetGyro();
            robot.TurnRightOneWheel(t_s, t_r);
            robot.TurnLeftOneWheel(t_s, t_r);
            GoForward();
            robot.TurnRightOneWheel(t_s, -t_c);
            for(int i = 0; i < 2; i++)
            {
                GoBack();
                // if(i == 1) resetGyro();
                robot.TurnRightOneWheel(t_s, t_r_c);
                GoForward();
                robot.TurnRightOneWheel(t_s, -t_r_c);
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
        void GoBack(const double dist = -32.0)
        {
            // robot.ForwardCmRoundAngle(d_s, dist,  false);
            robot.ForwardCmToAngle(d_s, dist, 0, false);
            robot.Deceleration(d_s, c_s, -16.0, 0, false);
            // robot.Deceleration(d_s, c_s, -16.0, robot.gyroSensor.get_angle(), false);
            robot.RunBothMotorsTimed(-c_s, 800);
        }
        void GoForward(const double dist = 40.0)
        {
            // robot.ForwardCmRoundAngle(d_s, dist, false);
            robot.ForwardCmToAngle(d_s, dist, 0, false);
            robot.Deceleration(d_s, c_s, 16.0, 0, false);
            // robot.Deceleration(d_s, c_s, 16.0, robot.gyroSensor.get_angle(), false);
            robot.GoUntilColor(c_s, robot.rearColorSensor, Color::Black);
        }

    private:
        RobosportRobot robot;
        const int d_s = 1000;
        const int t_s = 600;
        const int c_s = 300;

        const int t_c = 23;
        const int t_r_c = 25;
        const int t_r = 30;
        const int gyro_tol = 5;
};

int main()
{
    RobosportTests test;
    test.FullRunTest();
    return 0; 
}
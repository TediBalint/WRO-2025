#include "Robot/RobosportRobot.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Sound.h"
#include <thread>
#include <iostream>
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
            robot.CalibrateGyroSign();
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
        void UtilityTest()
        {
            Sound::beep();
            robot.ButtonPress();
            robot.SetForwardHandler<ForwardPIDControl>();
            robot.StartMotors();
            thread t([&]()
            {
                robot.UtilityControl();
            });
            for(int i = 0; i < 2; i++)
            {
                GoForward();
                robot.TurnRightOneWheel(d_s, -20);
                GoBack();
                robot.TurnRightOneWheel(d_s, 20);
            }
            robot.ForwardCmRoundAngle(d_s, 50.0);
            Loop();
            t.join();
            // while(true)
            // {
               
            // }
        }
        void Loop()
        {
            robot.TurnLeftOneWheel(d_s, 30);
            robot.TurnRightOneWheel(d_s, 30);
            robot.ForwardCmRoundAngle(d_s, -63);
            for(int i = 0; i < 2; i++)
            {
                robot.TurnLeftOneWheel(d_s, 20);
                GoForward();
                // if(robot.utilMotor1.is_overloaded()) Sound::speak("NEKIMENT A FALNAK");
                robot.TurnLeftOneWheel(d_s, -20);
                GoBack();
            }
            // robot.TurnLeftOneWheel(d_s, 20);
            // robot.ForwardCmRoundAngle(d_s, 50.0);
            robot.TurnRightOneWheel(d_s, 30);
            robot.TurnLeftOneWheel(d_s, 30);
            robot.ForwardCmRoundAngle(d_s, 50);
            robot.TurnRightOneWheel(d_s, -20);
            for(int i = 0; i < 3; i++)
            {
                GoBack();
                robot.TurnRightOneWheel(d_s, 20);
                GoForward();
                robot.TurnRightOneWheel(d_s, -20);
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
        void GoBack()
        {
            robot.ForwardCmRoundAngle(d_s, -58.0);
        }
        void GoForward()
        {
            robot.ForwardCmRoundAngle(d_s, 58.0);
        }

    private:
        RobosportRobot robot;
        const int d_s = 1000;
};

int main()
{
    RobosportTests test;
    test.UtilityTest();
    return 0;
}
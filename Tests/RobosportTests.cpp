#include "Robot/RobosportRobot.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Sound.h"
#include <thread>
#include "Movements/ForwardHandlers/ForwardPidControl.h"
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
            // robot.SetForwardHandler<ForwardPIDControl>();
            robot.StartMotors();
            // thread t([&]()
            // {
            //     robot.UtilityControl();
            // });
            for(int i = 0; i < 2; i++)
            {
                robot.ForwardCmRoundAngle(800, 60.0);
                robot.TurnRightOneWheel(600, -25);
                robot.ForwardCmRoundAngle(800, -65.0);
                robot.TurnRightOneWheel(600, 25);
            }
            robot.ForwardCmRoundAngle(800, 60.0);
            robot.TurnLeftOneWheel(800, 25);
            robot.TurnRightOneWheel(800, 25);
            for(int i = 0; i < 3; i++)
            {
                robot.ForwardCmRoundAngle(800, -70.0);
                robot.gyroSensor.calibrate_angle_and_rate();
                robot.TurnLeftOneWheel(800, 25);
                robot.ForwardCmRoundAngle(800, 60.0);
                robot.TurnLeftOneWheel(800, -25);
            }
            // t.join();
        }

    private:
        RobosportRobot robot;
};

int main()
{
    RobosportTests test;
    test.UtilityTest();
    return 0;
}
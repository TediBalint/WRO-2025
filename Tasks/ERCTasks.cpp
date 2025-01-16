#include "Robot/Robot.h"
#include "Movements/ForwardHandlers/ForwardNoGyro.h"
#include "Movements/ForwardHandlers/ForwardLinearControl.h"
#include "Movements/TurnOneWheelHandlers/TurnOneWheelLinear.h"
#include "Movements/TurnTwoWheelHandlers/TurnTwoWheelLinear.h"

using namespace std;
using namespace ev3fast;
using namespace robot;

// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tasks/ERCTasks.cpp -I./src -I./Fonts -lpthread

class ERCTasks
{
    public:
        ERCTasks()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D, INPUT_2, INPUT_3, INPUT_4, INPUT_1)
        {
            setup();
            start();      
            task1();      
        }
        void FullRun()
        {
            task1();
            task2();
        }
    private:
        void setup()
        {
            robot.SetForwardHandler<ForwardLinearControl>();
            robot.SetTurnOneWheelHandler<TurnOneWheelLinear>();
            robot.SetTurnTwoWheelHandler<TurnTwoWheelLinear>();
        }
        void start()
        {
            robot.lifterMotor.run_timed(500, 1000);
            robot.lifterMotor.wait_until_not_moving2();
            sleep(0.5);
            robot.gyroSensor.calibrate_angle_and_rate();
            sleep(0.5);
        }
        void task1()
        {
            robot.grabber_move(130, 500, false);
            robot.lift(400, false)
            robot.TurnRightOneWheel(1000, 60);
            robot.ForwardCm(1000, 52);
            robot.TurnLeftOneWheel(1000, 145);
            robot.ForwardCm(1000, 25);

        }
        void task2()
        {
        }
        void calib()
        {
            // robot.CalibrateGyroSign();
            robot.CalibrateColorSensors();
        }
        Robot robot;
};

int main()
{
    ERCTasks tasks;  
    return 0;
}
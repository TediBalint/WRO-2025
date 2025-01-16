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
            setColors();
        }
        void setColors()
        {
            Color::White = Color(251, 248, 250, 15);
            Color::Black = Color(40, 36, 38, 15);
            Color::Blue = Color(63, 87, 156, 15);
            Color::Red = Color(166, 44, 54, 15);
            Color::Cyan = Color(116, 174, 167, 15);
            Color::Orange = Color(230, 160, 93, 15);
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
            robot.grabber_move(150, 800, false);
            // robot.lift(400, false);
            robot.TurnRightOneWheel(1000, 60);
            robot.ForwardCm(800, 57);
            robot.TurnLeftOneWheel(1000, 148);
            robot.ForwardCm(800, 27);
            robot.ButtonPress();
            robot.TurnRight(400, 70);
            robot.ButtonPress();
            robot.ForwardCm(800, 17);
            robot.ButtonPress();
            robot.TurnLeft(800, 80);
            robot.ButtonPress();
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
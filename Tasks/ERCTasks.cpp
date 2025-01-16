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
            FullRun();
        }
        void FullRun()
        {
            setup();
            start();
            Engineers();
            SpareParts();
            Towers();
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
            Color::White.set_color(251, 248, 250, 15);
            Color::Black.set_color(40, 36, 38, 15);
            Color::Blue.set_color(63, 87, 156, 15);
            Color::Red.set_color(166, 44, 54, 15);
            Color::Cyan.set_color(116, 174, 167, 15);
            Color::Orange.set_color(230, 160, 93, 15);
        }
        void start()
        {
            robot.lifterMotor.run_timed(500, 1000);
            robot.lifterMotor.wait_until_not_moving2();
            sleep(0.5);
            robot.gyroSensor.calibrate_angle_and_rate();
            sleep(0.5);
        }
        void Engineers()
        {
            robot.grabber_move(150, 800, false);
            // robot.lift(400, false);
            robot.TurnRightOneWheel(1000, 60);
            robot.ForwardCm(800, 57);
            robot.TurnLeftOneWheel(1000, 145);
            robot.ForwardCm(800, 27);
            robot.ButtonPress();
            robot.TurnRightOneWheel(400, 70);
            // eddig volt tegnap

            robot.ButtonPress();
            robot.ForwardCm(800, 17);
            robot.ButtonPress();
            robot.TurnLeftOneWheel(800, 70);
            robot.ButtonPress();
            robot.ForwardCm(800, 90);
            robot.ButtonPress();
            robot.TurnLeftOneWheel(600, 130);
            robot.ButtonPress();
            robot.ForwardCm(500, -5);
            robot.ButtonPress();
            robot.AlignOnColor(200, Color::Black);
            robot.gyroSensor.calibrate_angle_and_rate();
            robot.gyroSensor.set_offset(220); // lehet hogy minusz kell
            // ezutan mar tudunk adott fokra kerekiteni eloremeneskor

            robot.ButtonPress();
            robot.ForwardCm(800, 22);
            
            robot.ButtonPress();
            robot.TurnToNextLeftAngleWithRightWheel(1000, 90); // lehet ez a fuggveny nem jo
            // robot.TurnToNextRightAngleWithRightWheel(1000, 90); // lehet ez a fuggveny nem jo
            // robot.TurnLeftOneWheel(1000, 50);

            robot.ButtonPress();
            robot.ForwardCm(1000, 35);
        }
        void SpareParts()
        {
            robot.ButtonPress();
            robot.ForwardCm(1000, -40);
            robot.ButtonPress();
            robot.TurnToNextAngleRight(800, 90); // robot.TurnRight(800, 90);
            robot.ButtonPress();
            robot.AlignOnColor(200, Color::White);
            robot.gyroSensor.calibrate_angle_and_rate();
            robot.gyroSensor.set_offset(180);
            robot.ButtonPress();

            robot.ForwardCm(600, 17);
            robot.ButtonPress();

            robot.TurnLeftOneWheel(400, 45);
            robot.ButtonPress();
            robot.ForwardCm(800, 28);
            robot.ButtonPress();
            robot.TurnLeftOneWheel(800, 95);
            robot.ButtonPress();
            robot.ForwardCm(1000, 80); // talaljunk be a ket vonal koze
            robot.ButtonPress();

            robot.TurnToNextRightAngleWithRightWheel(800, 90); // robot.TurnRightOneWheel(800, 50);
            robot.ButtonPress();
            robot.ForwardCm(800, 10, false);
            robot.Deceleration(800, 200, 6, robot.gyroSensor.get_angle(), false);
            robot.AlignOnColor(200, Color::Black);
            robot.gyroSensor.calibrate_angle_and_rate();
            robot.gyroSensor.set_offset(270); // lehet hogy 90
            robot.ButtonPress();
            
            robot.ForwardCm(600, 5);
            robot.ButtonPress();
            robot.TurnToNextLeftAngleWithRightWheel(800, 90); // robot.TurnLeftOneWheel(800, 90);
            robot.ButtonPress();
            robot.grab(500, 500);
            robot.lift(Robot::_LIFTER_MAX); // esetleg lehetne false de risky
            robot.ForwardCm(600, 10);
            robot.release(130);
            robot.ForwardCm(600, -10);
            robot.ButtonPress();
        }
        void Towers()
        {
            robot.lift(Robot::_LIFTER_MIN, false);
            robot.TurnToNextLeftAngleWithRightWheel(1000, 90); // robot.TurnLeftOneWheel(1000, 90);
            robot.ButtonPress();
            robot.grabber_move(Robot::_GRABBER_MAX, 500, false);
            robot.ForwardCm(1000, 190);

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
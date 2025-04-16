#include "Robot/Robot.h"
#include "Movements/ForwardHandlers/ForwardNoGyro.h"
#include "Movements/ForwardHandlers/ForwardLinearControl.h"
#include "Movements/TurnOneWheelHandlers/TurnOneWheelLinear.h"
#include "Movements/TurnTwoWheelHandlers/TurnTwoWheelLinear.h"
#include <string>
#include "EV3Fast/Sound.h"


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
        }
        void FullRun()
        {
            setup();
            Engineers();
            First2SpareParts();
            Second2SpareParts();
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
        void Engineers()
        {
            robot.grabber_move(150, 800, false);
            robot.lift(500, false);
            // robot.lift(400, false);
            robot.ForwardCm(800, 10);
            robot.TurnRight(800, 65);
            robot.ForwardCm(800, 65);
            robot.TurnLeftOneWheel(1000, 155);
            robot.ForwardCm(800, 40);
            robot.TurnRightOneWheel(1000, 90);
            robot.ForwardCm(800, 16);
            robot.TurnLeftOneWheel(1000, 89);
            robot.ForwardCm(800, 115);
            robot.TurnLeftOneWheel(600, 130);
        }
        void First2SpareParts()
        {
            robot.AlignOnColor(200, Color::Black);
            robot.ForwardCm(600, 22);
            robot.TurnLeftOneWheel(1000, 52);
            robot.ForwardCm(1000, 35);
            robot.lift(300, false);
            robot.ForwardCm(1000, -36);
            robot.TurnRight(800, 88);
            robot.lift(Robot::_LIFTER_MIN);
            robot.grabber_move(Robot::_GRABBER_MAX, 500, false);
            robot.AlignOnColor(200, Color::White);
            robot.AlignOnColor(200, Color::Black);
            sleep(0.5);
            robot.gyroSensor.calibrate_angle_and_rate();
            robot.gyroSensor.set_offset(180);
            robot.ForwardCm(600, 6);
            robot.TurnLeftOneWheel(800, 45);
            robot.ForwardCm(400, 11);
            robot.grab();
            robot.lift(880, false);
            robot.ForwardCm(1000, 16);
            robot.TurnLeftOneWheel(1000, 50);
            robot.ForwardCm(1000, 54);
            robot.TurnLeftOneWheel(1000, 52);
            robot.ForwardCm(1000, 80.5);
            sleep(0.1);
            robot.TurnLeft(400, 20);
            sleep(0.5);
            robot.release(Robot::_GRABBER_MAX);
            sleep(0.5);
            robot.TurnRight(400, 20);
            sleep(0.3);
            robot.ForwardCm(800, -5);
            robot.TurnRightOneWheel(1000, -45);
            robot.ForwardCm(800, 2.5);
            robot.TurnRightOneWheel(1000, -90);
            robot.ForwardCm(800, -3);
        }
        void Second2SpareParts()
        {
            robot.grabber_move(Robot::_GRABBER_MAX);
            robot.AlignOnColor(200, Color::White);
            robot.AlignOnColor(200, Color::Black);
            sleep(0.3);
            robot.TurnLeftOneWheel(800, 16);
            robot.lift(Robot::_LIFTER_MIN, false);
            robot.ForwardCm(600, 53);
            robot.TurnLeftOneWheel(1000, 32);
            robot.ForwardCm(600, 60);
            robot.TurnLeftOneWheel(800, 30);
            robot.ForwardCm(600, 10);
            robot.grab();
            robot.TurnLeftOneWheel(1000, 150);
            robot.lift(860, false);
            robot.ForwardCm(1000, 132);
            robot.TurnLeft(400, 30);
            sleep(0.5);
            robot.release(Robot::_GRABBER_MAX);
            sleep(0.5);
            robot.TurnRight(400, 30);
            robot.ForwardCm(800, -8);
            robot.lift(Robot::_LIFTER_MIN, false);
            robot.TurnRightOneWheel(1000, -130);
            robot.ForwardCm(800, -7);
            robot.AlignOnColor(200, Color::Black);
            // hululu
        }
        void Towers()
        {
            robot.ForwardCm(800, 5);
            robot.TurnRightOneWheel(1000, 70);
            robot.ForwardCm(800, 11);
            robot.TurnLeftOneWheel(1000, 72);
            robot.ForwardCm(1000, 150);
            robot.grab();
            robot.lift(100);
            robot.TurnRightOneWheel(800, 5);
            robot.release(Robot::_GRABBER_MAX);
            robot.ForwardCm(800, 6);
            robot.grab();
            robot.TurnRight(1000, 215);

            // szedjuk fel a tornyot es alljunk feherre
            robot.AlignOnColor(200, Color::White);
            robot.TurnLeftOneWheel(1000, 35);
            robot.ForwardCm(1000, 70);
            robot.TurnRight(1000, 45);
            robot.release(Robot::_GRABBER_MAX);
            robot.ForwardCm(800, -10);
            robot.lift(Robot::_LIFTER_MAX);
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
    tasks.FullRun();
    return 0;
}
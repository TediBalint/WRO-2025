#include "Robot/Robot.h"

using namespace std;
using namespace ev3fast;
using namespace robot;

// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tests/UtilityTests.cpp -I./src -I./Fonts -lpthread

class UtilityTests
{
    public:
        UtilityTests()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D, INPUT_2, INPUT_1, INPUT_4)
        {
        }
        void LiftTest()
        {
            robot.lift(Robot::_LIFTER_MAX);
            robot.lift(Robot::_LIFTER_MIN);
        }
        void GrabberMoveTest()
        {
            robot.grabber_move(Robot::_GRABBER_MAX);
            robot.grabber_move(Robot::_GRABBER_MIN);
        }
        void GrabberGrabTest()
        {
            robot.grab();
        }
        void LifterMeres()
        {
            robot.lifterMotor.stop(ev3fast::MediumMotor::STOP_ACTION_COAST);
            // robot.lifterMotor.run_forever(0);
            // robot.lifterMotor.run_direct(0); valamelyik jo
            cerr << "lifterpos: " << robot.lifterMotor.get_position_angle(); 
        }
        void GrabberMeres()
        {
            robot.grabberMotor.stop(ev3fast::MediumMotor::STOP_ACTION_COAST);
            // robot.lifterMotor.run_forever(0);
            // robot.lifterMotor.run_direct(0); valamelyik jo
            cerr << "GrabberPos: " << robot.grabberMotor.get_position_angle() << endl; 
        }
    private:
        Robot robot;
};

int main()
{
    test.TestForwardLagrangeInterpolationControl();
    return 0;
}
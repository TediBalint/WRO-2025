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
            while (true)
            {
                cerr << "Lifterpos: " << robot.lifterMotor.get_position_angle(); 
            }
        }
        void LifterMeresAuto()
        {
            robot.lifterMotor.run_timed(4000, -200, ev3fast::MediumMotor::STOP_ACTION_HOLD);
            while (true)
            {
                cerr << "Lifterpos: " << robot.lifterMotor.get_position_angle(); 
            }   
        }
        void GrabberMeres()
        {
            robot.grabberMotor.stop(ev3fast::MediumMotor::STOP_ACTION_COAST);
            while (true)
            {
                cerr << "GrabberPos: " << robot.grabberMotor.get_position_angle() << endl; 
            }   
        }
    private:
        Robot robot;
};

int main()
{
    UtilityTests tests;
    for (size_t i = 0; i < 10; i++)
    {
        tests.GrabberMoveTest();
    }    

    return 0;
}
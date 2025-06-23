#include "RobomissionUtilityMotors.h"
#include <unistd.h>         
#include "EV3Fast/Button.h"
#include "EV3Fast/Sound.h"

namespace robot
{
    RobomissionUtilityMotors::RobomissionUtilityMotors(const std::string& grabber_port, const std::string& lifter_port) 
    : grabberMotor(grabber_port), lifterMotor(lifter_port)
    {
        grabberMotor.set_polarity(ev3fast::MediumMotor::POLARITY_NORMAL).set_position_angle(0);
        // grabberMotor.set_position_angle(0);
        lifterMotor.set_position_angle(0);
    }
    void RobomissionUtilityMotors::lift(const int position_sp, const bool wait, const int speed_sp)
    {
        lifterMotor.run_to_abs_pos(-position_sp, speed_sp, ev3fast::MediumMotor::STOP_ACTION_COAST);
        if(wait)
        {
            lifterMotor.wait_until_not_moving();
        }
    }
    void RobomissionUtilityMotors::grab(const int speed_sp, const int hold_speed)
    {
        grabber_move(_GRAB_POS, speed_sp, true);
        grabberMotor.run_forever(hold_speed);
    }
    void RobomissionUtilityMotors::release(const int position_sp, const int speed_sp, const bool wait)
    {
        grabberMotor.stop();
        grabber_move(position_sp, speed_sp, wait);
    }
    void RobomissionUtilityMotors::reset()
    {
        ev3fast::Sound::beep();
        ev3fast::Button::ButtonPress();

        grabberMotor.run_timed(1000, 300);
        grabberMotor.wait_until_not_moving();
        // lifterMotor.run_timed(1000, 300);
        // lifterMotor.wait_until_not_moving();
        lifterMotor.set_position_angle(0); // 14 volt ????
        grabberMotor.set_position_angle(0); // - 20 volt ????
        grabberMotor.stop(ev3fast::MediumMotor::STOP_ACTION_COAST);
        lifterMotor.stop(ev3fast::MediumMotor::STOP_ACTION_COAST);
    }
    void RobomissionUtilityMotors::grabber_move(const int position_sp, const int speed_sp, const bool wait)
    {
        grabberMotor.run_to_abs_pos(-position_sp, speed_sp, ev3fast::MediumMotor::STOP_ACTION_BRAKE);
        if(wait)
        {
            grabberMotor.wait_until_not_moving();
        }
    }
}
#include "MoveMotors.h"
#include "EV3Fast/Cache.h"          
#include <cstdio>    
#include "EV3Fast/Funcs.h"

namespace robot
{
    MoveMotors::MoveMotors(const std::string& left_motor_port, const std::string& right_motor_port)
    : leftMotor(left_motor_port), rightMotor(right_motor_port)
    {
        ev3fast::Cache::make_int_char_cache_table(SPEED_CACHE_SIZE);
        leftMotor.set_polarity(ev3fast::MediumMotor::POLARITY_INVERSED);
        SetRamp(100, 100);
        ResetPosition();
    }
    void MoveMotors::RunBothMotors(const int left_speed, const int right_Speed)
    {
        SetSpeedSp(left_speed, right_Speed);
        leftMotor.run_forever();
        rightMotor.run_forever();
    }
    void MoveMotors::RunBothMotors(std::pair<int, int> speeds)
    {
        SetSpeedSp(speeds.first, speeds.second);
        leftMotor.run_forever();
        rightMotor.run_forever();
    }
    void MoveMotors::RunBothMotorsTimed(const int speed, const int time_sp, const bool stop)
    {
        SetSpeedSp(speed, speed);
        SetTimeSp(time_sp);
        leftMotor.run_timed();
        rightMotor.run_timed();
        ev3fast::sleep(0.2);
        if(stop) waitUntilNotMoving2();
    }
    void MoveMotors::RunBothMotorsTimed2(const int speed, const int time_sp, const bool stop)
    {
        SetSpeedSp(speed, speed);
        SetTimeSp(time_sp);
        leftMotor.run_timed();
        rightMotor.run_timed();
        ev3fast::sleep(0.1);
        if(stop) waitUntilNotMoving();
    }
    void MoveMotors::WaitUntilAbsSpeed(const int speed, const int offset) const
    {
        while (abs(leftMotor.get_speed()) < abs(speed) - offset || abs(rightMotor.get_speed()) < abs(speed) - offset)
        {
        }
    }
    void MoveMotors::SetStopAction(const char *stop_action)
    {
        leftMotor.set_stop_action(stop_action);
        rightMotor.set_stop_action(stop_action);
    }
    void MoveMotors::StopBothMotors()
    {
        leftMotor.stop();
        rightMotor.stop();
    }
    void MoveMotors::StopBothMotors(const char* stop_action)
    {
        SetStopAction(stop_action);
        leftMotor.stop();
        rightMotor.stop();
    }
    void MoveMotors::SetRamp(const int left_ramp_up, const int right_ramp_up, const int left_ramp_down, const int right_ramp_down)
    {
        leftMotor.set_ramp_up_sp(left_ramp_up);
        leftMotor.set_ramp_down_sp(left_ramp_down);
        rightMotor.set_ramp_up_sp(right_ramp_up);
        rightMotor.set_ramp_down_sp(right_ramp_down);
    }
    void MoveMotors::SetRamp(const int ramp_up, const int ramp_down)
    {
        SetRamp(ramp_up, ramp_up, ramp_down, ramp_down);
    }
    void MoveMotors::ResetPosition()
    {
        leftMotor.reset_position();
        rightMotor.reset_position();
    }
    void MoveMotors::TurnAnglesLeft(int amount, int speed)
    {
        SetStopAction(ev3fast::MediumMotor::STOP_ACTION_HOLD);
        RunBothMotors(-1 * speed, speed);
        while (abs(GetPositionDiffAngle()) < amount)
        {
        }
        StopBothMotors();
    }
    void MoveMotors::SetPositionAngle(const int left_position, const int right_position)
    {
        leftMotor.set_position_angle(left_position);
        rightMotor.set_position_angle(right_position);
    }
    void MoveMotors::SetPositionCm(const int left_position_cm, const int right_position_cm)
    {
        leftMotor.set_position_cm(left_position_cm);
        rightMotor.set_position_cm(right_position_cm);
    }
    void MoveMotors::SetTimeSp(const int time_sp)
    {
        leftMotor.set_time_sp(time_sp);
        rightMotor.set_time_sp(time_sp);
    }
    void MoveMotors::SetSpeedSp(const int left_speed, const int right_speed)
    {
        leftMotor.set_speed_sp(left_speed);
        rightMotor.set_speed_sp(right_speed);
    }
    void MoveMotors::PrintMotorSpeedInfo()
    {
        fprintf(stderr, "leftSpeed: %d rightSpeed: %d leftSpeed_sp: %d rightSpeed_sp: %d\n", leftMotor.get_speed(), rightMotor.get_speed(), leftMotor.get_speed_sp(), rightMotor.get_speed_sp());
    }
    void MoveMotors::PrintMotorPositionInfo()
    {
        fprintf(stderr, "leftPosAngle: %d rightPosAngle: %d leftPosCm: %f rightPosCm: %f\n", leftMotor.get_position_angle(), rightMotor.get_position_angle(), leftMotor.get_position_cm(), rightMotor.get_position_cm());
    }
    void MoveMotors::RunBothMotorsForCm(const int speed, const double distance_cm, const bool stop)
    {
        leftMotor.run_to_rel_pos(distance_cm*ev3fast::MediumMotor::_ANGLE_TO_CM, speed);
        rightMotor.run_to_rel_pos(distance_cm*ev3fast::MediumMotor::_ANGLE_TO_CM, speed);
        ev3fast::sleep(0.3);
        if(stop) waitUntilNotMoving2();
        else RunBothMotors(speed, speed);
    }
}
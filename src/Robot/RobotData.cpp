#include "RobotData.h"
#include <sstream>

namespace robot
{
    RobotData::RobotData(const int angle, const int left_motor_angle, const int right_motor_angle)
    : _angle(angle), _left_position(left_motor_angle), _right_position(right_motor_angle)
    {
    }
    RobotData::RobotData(Robot &robot)
    {
        SetData(robot);
    }
    void RobotData::SetData(Robot &robot)
    {
        _angle = robot.gyroSensor.get_angle();
        _left_position = robot.leftMotor.get_position_angle();
        _right_position = robot.rightMotor.get_position_angle();
    }
    void RobotData::Print()
    {
        fprintf(stderr, "%s", GetDefaultString().c_str());
    }
    void RobotData::Print(const std::string& s)
    {
        fprintf(stderr, "%s", s.c_str());
    }
    void RobotData::Debug(Robot &robot)
    {
        robot.DebugText(GetDefaultString());
    }
    void RobotData::Debug(Robot &robot, const std::string& s)
    {
        robot.DebugText(s);
    }
    std::string RobotData::GetDefaultString() const
    {
        std::stringstream ss;
        ss  << _angle << ";" << _left_position << ";" << _right_position; 
        return ss.str();
    }
}
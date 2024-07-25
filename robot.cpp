#include "robot.h"
#include <ev3fast.h>

namespace Robot
{
    using ev3fast;
    using std;

    Robot::Robot(string leftMotorPort, string rightMotorPort, string lifterMotorPort, string grabberMotorPort, string gyroPort, string leftColorSensorPort, string rightColorSensorPort)
    {
        leftMotor(leftMotorPort);
        rightMotor(rightMotorPort);
        lifterMotor(lifterMotorPort);
        grabberMotor(grabberMotorPort);
        gyroSensor(gyroPort);
        leftColorSensor(leftColorSensorPort);
        rightColorSensor(rightColorSensorPort);
    }

    Robot::Robot(string leftMotorPort, string rightMotorPort, string gyroPort)
    {
        leftMotor(leftMotorPort);
        rightMotor(rightMotorPort);
        gyroSensor(gyroPort);
    }
    void Robot::setMotorSpeed(int leftSpeed, int rightSpeed)
    {  
        leftMotor.set_speed_sp(leftSpeed);
        rightMotor.set_speed_sp(rightSpeed);
    }
}

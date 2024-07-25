#include <ev3fast.h>

using namespace ev3fast;
using namespace std;

namespace Robot
{
class Robot
{
    public:
        MediumMotor leftMotor;
        MediumMotor rightMotor;
        MediumMotor lifterMotor;
        MediumMotor grabberMotor;

        GyroSensor gyroSensor;
        ColorSensor leftColorSensor;
        ColorSensor rightColorSensor;

        Robot(string leftMotorPort, string rightMotorPort, string lifterMotorPort, string grabberMotorPort, string gyroPort, string leftColorSensorPort, string rightColorSensor);
        Robot(string leftMotorPort, string rightMotorPort, string gyroPort);
        

    private:
        void runBothMotors(int leftSpeed, int rightSpeed);
        void setMotorSpeed(int leftSpeed, int rightSpeed);
        void stop(string stop_action);
}
}

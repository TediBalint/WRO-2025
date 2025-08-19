#ifndef ROBOSPORTROBOT_H
#define ROBOSPORTROBOT_H 

#include "Robot.h"
#include "RobosportUtilityMotors.h"
#include "EV3Fast/Devices/Sensors/TouchSensor.h"
#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2Camera.h"
#include "CameraProcessor.h"

namespace robot
{
    class RobosportRightRobot : public Robot, public RobosportUtilityMotors
    {
        public:
            RobosportRightRobot
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& util_motor1_port, const std::string& util_motor2_port,
                const std::string& left_color_sensor_port, const std::string& right_color_sensor_port,
                const std::string& gyro_sensor_port, const std::string& touch_sensor_port,
                const int camera_port, const std::string& rear_color_sensor_port = ""
            );
            RobosportRightRobot
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& util_motor1_port, const std::string& util_motor2_port,
                const std::string& gyro_sensor_port, const std::string& touch_sensor_port, 
                const int camera_port, const std::string& rear_color_sensor_port = ""
            );
            void UtilityControl();
            void UtilityControlAgaintsBlack();
            void StartCamera();
            void StopCamera();
            void GatherData(const int run_count,PurpleDecision side);

            ev3fast::TouchSensor touchSensor;
            ev3fast::Pixy2Camera camera;
            PurpleDecision decision = PurpleDecision::Undecided;
            

        private: 
            const int _SENDSPEED = 1500;
            CameraProcessor cameraProcessor;


    };
}


#endif // !ROBOSPORTROBOT_H
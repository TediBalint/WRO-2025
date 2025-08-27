#ifndef ROBOSPORTROBOTRIGHTCAMERAROBOT_H
#define ROBOSPORTROBOTRIGHTCAMERAROBOT_H 

#include "Robot.h"
#include "RobosportUtilityMotors.h"
#include "EV3Fast/Devices/Sensors/TouchSensor.h"
#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2Camera.h"
#include "CameraProcessor.h"

namespace robot
{
    class RobosportRightCameraRobot : public Robot, public RobosportUtilityMotors
    {
        public:
            RobosportRightCameraRobot
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& util_motor1_port, const std::string& util_motor2_port,
                const std::string& left_color_sensor_port, const std::string& right_color_sensor_port,
                const std::string& gyro_sensor_port, const std::string& touch_sensor_port,
                const int camera_port, const std::string& rear_color_sensor_port = ""
            );
            RobosportRightCameraRobot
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
            PurpleDecision decision = PurpleDecision::None;
            

        private: 
            const int _SENDSPEED = 1500;
            CameraProcessor cameraProcessor;


    };
}


#endif // !ROBOSPORTROBOTRIGHTCAMERAROBOT_H
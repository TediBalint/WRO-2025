#include "RobosportRightCameraRobot.h"
#include "EV3Fast/Color/Color.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Devices/Motors/Mediummotor.h"
#include "Movements/TurnOneWheelHandlers/TurnOneWheelLinearRightRobot.h"
#include "Movements/TurnTwoWheelHandlers/TurnTwoWheelLinearRightRobot.h"
#include <cmath>
#include <vector>
#include <sstream>
#include <string>

namespace robot
{
    RobosportRightCameraRobot::RobosportRightCameraRobot
    (
        const std::string &left_motor_port, const std::string &right_motor_port, 
        const std::string &util_motor1_port, const std::string &util_motor2_port, 
        const std::string &left_color_sensor_port, const std::string &right_color_sensor_port, 
        const std::string &gyro_sensor_port, const std::string& touch_sensor_port,
        const int camera_port, const std::string &rear_color_sensor_port
    )
    : Robot(left_motor_port, right_motor_port, left_color_sensor_port, right_color_sensor_port, gyro_sensor_port, rear_color_sensor_port),
    RobosportUtilityMotors(util_motor1_port, util_motor2_port), touchSensor(touch_sensor_port), camera(0), cameraProcessor(camera) 
    {
        leftColorSensor.SetMax(400);
        rightColorSensor.SetMax(400);
        utilMotor1.set_polarity(ev3fast::MediumMotor::POLARITY_INVERSED);
        SetTurnOneWheelHandler<TurnOneWheelLinearRightRobot>();
        SetTurnTwoWheelHandler<TurnTwoWheelLinearRightRobot>();
    }

    RobosportRightCameraRobot::RobosportRightCameraRobot
    (
        const std::string &left_motor_port, const std::string &right_motor_port,
        const std::string &util_motor1_port, const std::string &util_motor2_port,
        const std::string &gyro_sensor_port, const std::string &touch_sensor_port,
        const int camera_port, const std::string &rear_color_sensor_port
    )
    : Robot(left_motor_port, right_motor_port, "", "", gyro_sensor_port, rear_color_sensor_port),
    RobosportUtilityMotors(util_motor1_port, util_motor2_port), touchSensor(touch_sensor_port), camera(camera_port), cameraProcessor(camera)
    {
        utilMotor1.set_polarity(ev3fast::MediumMotor::POLARITY_INVERSED);
        SetTurnOneWheelHandler<TurnOneWheelLinearRightRobot>();
        SetTurnTwoWheelHandler<TurnTwoWheelLinearRightRobot>();
    }

    void RobosportRightCameraRobot::UtilityControl()
    {
        utilMotor1.run_forever(_SENDSPEED);
        while (true)
        {
            if(gyroSensor.get_angle() > 10)
            {
                utilMotor1.run_forever(_SENDSPEED);
            }
            else
            {
                utilMotor1.run_forever(_SENDSPEED);
            }
        }
    }
    void RobosportRightCameraRobot::UtilityControlAgaintsBlack()
    {
        utilMotor1.run_forever(_SENDSPEED);
        while (true)
        {
            utilMotor1.run_forever(_SENDSPEED);
        }
    }

    void RobosportRightCameraRobot::StartCamera()
    {  
        cameraProcessor.Start();
    }
    void RobosportRightCameraRobot::StopCamera()
    {
        cameraProcessor.Stop();
        decision = cameraProcessor.GetDecision();
    }
    void RobosportRightCameraRobot::GatherData(const int run_count, PurpleDecision side)
    {
        const std::string header = "left_count;right_count;purple_count;loop_count;left_sum;right_sum;y;pred_y\n";
        DebugText(header);
        for(int i = 0; i < run_count; i++)
        {
            StartCamera();
            ButtonPress();
            StopCamera();
            cameraProcessor.GetDecision();
            cameraProcessor.ResetAttr();
            CacheText(cameraProcessor.GetDataString());
            std::ostringstream oss;
            oss << ";" << side << ";" << cameraProcessor.GetDecision() << "\n";
            CacheText(oss.str());
            DebugCachedText();
        }       
    }
}

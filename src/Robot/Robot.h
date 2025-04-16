#ifndef ROBOT_H
#define ROBOT_H

#include <string>          
#include <memory>          
#include <unordered_map>   
#include <functional>      

#include "MoveMotors.h"
#include "UtilityMotors.h"
#include "Sensors.h"
#include "Debugger.h"

#include "EV3Fast/Color/Color.h"
#include "EV3Fast/Stopwatch.h" 

#include "Movements/TurnTwoWheelHandler.h"    
#include "Movements/ForwardHandler.h"
#include "Movements/TurnOneWheelHandler.h"    

namespace robot
{

    /*
    tests:
        arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") -I./src -I./Fonts -lpthread       full
        arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src/EV3Fast -name "*.cpp") -I./src -I./Fonts -lpthread
        arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src/Math -name "*.cpp") -I./src -I./Fonts -lpthread
        arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src/MotorControl -name "*.cpp") -I./src -I./Fonts -lpthread -> 1 exitstatus mert ev3fast-ot nem compileolja bele de tesztnek jo
        arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src/Movements -name "*.cpp") -I./src -I./Fonts -lpthread
    */

    class ForwardHandler;
    class TurnOneWheelHandler;
    class TurnTwoWheelHandler;

    class Robot : public MoveMotors, public UtilityMotors, public Sensors, public Debugger
    {
        public:
            ev3fast::Stopwatch sw;
            Robot
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& grabber_port, const std::string& lifter_port, 
                const std::string& left_color_sensor_port, const std::string& right_color_sensor_port,
                const std::string& gyro_sensor_port, const std::string& rear_color_sensor_port
            );
            Robot
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& grabber_port, const std::string& lifter_port, 
                const std::string& left_color_sensor_port,const std::string& right_color_sensor_port, const std::string& gyro_sensor_port
            );
            Robot
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& grabber_port, const std::string& lifter_port, 
                const std::string& gyro_sensor_port
            );
            
            // Robot
            // (
            //     const std::string& left_motor_port, const std::string& right_motor_port,
            //     const std::string& gyro_sensor_port
            // );
            // right is positive, left is negative

            void TurnLeft(int speed, const int degrees, const bool stop = true);
            void TurnRight(int speed, const int degrees, const bool stop = true);
            void TurnToAngle(const int speed, const int target_angle, const bool stop = true);
            void TurnToNextAngleLeft(const int speed, const int angle, const bool stop = true);
            void TurnToNextAngleRight(const int speed, const int angle, const bool stop = true);
            
            void TurnLeftOneWheel(const int speed, const int degrees, const bool stop = true);
            void TurnRightOneWheel(const int speed, const int degrees, const bool stop = true);

            void TurnToAngleWithRightWheel(const int speed, const int angle, const bool stop = true);
            void TurnToAngleWithLeftWheel(const int speed, const int angle, const bool stop = true);

            void TurnToNextLeftAngleWithLeftWheel(const int speed, const int round_angle, const bool stop = true);
            void TurnToNextRightAngleWithLeftWheel(const int speed, const int round_angle, const bool stop = true);
            void TurnToNextLeftAngleWithRightWheel(const int speed, const int round_angle, const bool stop = true);
            void TurnToNextRightAngleWithRightWheel(const int speed, const int round_angle, const bool stop = true);

            void Acceleration(const int start_speed, const int max_speed, const double distance_cm, const int target_angle);

            void ForwardMiddle(const int speed, const double distance_cm, const int target_angle);

            void Deceleration(const int start_speed, const int min_speed, const double distance_cm, const int target_angle, const bool stop = true);

            void ForwardCmToAngle(const int speed, const double distance_cm, const int target_angle, const bool stop = true);

            void ForwardCm(const int speed, const double distance_cm, const bool stop = true, const int offset = 0);
            // positive offset -> right     negative offset -> left

            void ForwardCmRoundAngle(const int speed, const double distance_cm, const bool stop = true, const int round_angle = 90);

            void ForwardSecs(const int speed, const double time, const bool calibrate = true);
            void GoUntilColor(const int speed, ev3fast::ColorSensor& color_sensor, const ev3fast::Color color, const bool stop = true);
            void AlignOnColor(const int speed, const ev3fast::Color color, const bool stop = true);
            
            void ForwardUntilColorOrCm(const int speed, const double distance_cm, ev3fast::ColorSensor& coor_sensor, const ev3fast::Color color, const bool stop = true);
            void CalibrateGyroSign();
            void CalibrateColorSensors();

            template <typename Turn_Two_Wheel_Handler>
            void SetTurnTwoWheelHandler() 
            {
                static_assert(std::is_base_of<TurnTwoWheelHandler, Turn_Two_Wheel_Handler>::value, "SetTurnTwoWheelHandler called with wrong typename: must be derived from TurnTwoWheelHandler");
                _turn_two_wheel_handler = std::make_unique<Turn_Two_Wheel_Handler>(*this);
            }
            template <typename Turn_One_Wheel_Handler>
            void SetTurnOneWheelHandler()
            {
                static_assert(std::is_base_of<TurnOneWheelHandler, Turn_One_Wheel_Handler>::value, "SetTurnOneWheelHandler called with wrong typename: must be derived from TurnOneWheelHandler");
                _turn_one_wheel_hander = std::make_unique<Turn_One_Wheel_Handler>(*this);
            }
            template <typename Forward_Handler>
            void SetForwardHandler()
            {
                static_assert(std::is_base_of<ForwardHandler, Forward_Handler>::value, "SetForwardHandler called with wrong typename: must be derived from ForwardHandler");
                _forward_handler = std::make_unique<Forward_Handler>(*this);
            }

        private:
            void starting();

            Debugger _func_debugger;

            std::unique_ptr<ForwardHandler> _forward_handler;
            std::unique_ptr<TurnTwoWheelHandler> _turn_two_wheel_handler;
            std::unique_ptr<TurnOneWheelHandler> _turn_one_wheel_hander;
    };

}

#endif // ROBOT_H
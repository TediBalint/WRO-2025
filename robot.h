#pragma once

#include "ev3fast.h"
#include <string>
#include <fstream>
#include <thread>
#include <functional>
#include <sstream>
#include <memory>
#include <unordered_map>
#include "movements.h"

using namespace ev3fast;
using namespace std;

namespace robot
{




















class Robot : public MoveMotors, public UtilityMotors, public Sensors, public Debugger
{
    public:
        
        Stopwatch sw;

        Robot
        (
            const string& left_motor_port, const string& right_motor_port,
            const string& grabber_port, const string& lifter_port, 
            const string& left_color_sensor_port,const string& right_color_sensor_port, const string& gyro_sensor_port
        );
        Robot
        (
            const string& left_motor_port, const string& right_motor_port,
            const string& grabber_port, const string& lifter_port, 
            const string& gyro_sensor_port
        );
        // right is positive, left is negative

        inline void TurnLeft(int speed, const int degrees, const bool stop = true) {_turn_handler->TurnLeft(speed, degrees, stop);}
        inline void TurnRight(int speed, const int degrees, const bool stop = true){_turn_handler->TurnRight(speed, degrees, stop);}
        inline void TurnToAngle(const int speed, const int target_angle, const bool stop = true){_turn_handler->TurnToAngle(speed, target_angle, stop);}
        inline void TurnToNextAngleLeft(const int speed, const int angle, const bool stop = true){_turn_handler->TurnToNextAngleLeft(speed, angle, stop);}
        inline void TurnToNextAngleRight(const int speed, const int angle, const bool stop = true){_turn_handler->TurnToNextAngleRight(speed, angle, stop);}
        
        inline void TurnLeftOneWheel(const int speed, const int degrees, const bool stop = true){_turn_one_wheel_hander->TurnLeftOneWheel(speed, degrees, stop);}
        inline void TurnRightOneWheel(const int speed, const int degrees, const bool stop = true){ _turn_one_wheel_hander->TurnRightOneWheel(speed, degrees, stop);}

        inline void TurnToAngleWithRightWheel(const int speed, const int angle, const bool stop = true){_turn_one_wheel_hander->TurnToAngleWithRightWheel(speed, angle, stop);}
        inline void TurnToAngleWithLeftWheel(const int speed, const int angle, const bool stop = true){_turn_one_wheel_hander->TurnToAngleWithLeftWheel(speed, angle, stop);}

        inline void TurnToNextLeftAngleWithLeftWheel(const int speed, const int round_angle, const bool stop = true){_turn_one_wheel_hander->TurnToNextLeftAngleWithLeftWheel(speed, round_angle, stop);}
        inline void TurnToNextRightAngleWithLeftWheel(const int speed, const int round_angle, const bool stop = true){_turn_one_wheel_hander->TurnToNextRightAngleWithLeftWheel(speed, round_angle, stop);}
        inline void TurnToNextLeftAngleWithRightWheel(const int speed, const int round_angle, const bool stop = true){_turn_one_wheel_hander->TurnToNextLeftAngleWithRightWheel(speed, round_angle, stop);}
        inline void TurnToNextRightAngleWithRightWheel(const int speed, const int round_angle, const bool stop = true){_turn_one_wheel_hander->TurnToNextRightAngleWithRightWheel(speed, round_angle, stop);}

        inline void Acceleration(const int start_speed, const int max_speed, const double distance_cm, const int target_angle){_forward_handler->Acceleration(start_speed, max_speed, distance_cm, target_angle);}

        inline void ForwardMiddle(const int speed, const double distance_cm, const int target_angle){_forward_handler->ForwardMiddle(speed, distance_cm, target_angle);}

        inline void Deceleration(const int start_speed, const int min_speed, const double distance_cm, const int target_angle, const bool stop = true){_forward_handler->Deceleration(start_speed, min_speed, distance_cm, target_angle, stop);}

        inline void ForwardCmToAngle(const int speed, const double distance_cm, const int target_angle, const bool stop = true){_forward_handler->ForwardCmToAngle(speed, distance_cm, target_angle, stop);}

        inline void ForwardCm(const int speed, const double distance_cm, const bool stop = true){ForwardCmToAngle(speed, distance_cm, gyroSensor.get_angle(), stop);}

        inline void ForwardCmRoundAngle(const int speed, const double distance_cm, const bool stop = true, const int round_angle = 90)
        {ForwardCmToAngle(speed, distance_cm, gyroSensor.get_rounded_angle(round_angle), stop);}

        void ForwardSecs(const int speed, const double time, const bool calibrate = true);
        void GoUntilColor(const int speed, ColorSensor& color_sensor, const Color color, const bool stop = true);
        void calibrate_gyro_sign();

        template <typename Turn_Handler>
        void SetTurnHandler() 
        {
            static_assert(is_base_of<TurnTwoWheelHandler, Turn_Handler>::value, "SetTurnHandler called with wrong typename: must be derived from TurnHandler");
            _turn_handler = make_unique<Turn_Handler>(*this);
        }
        template <typename Turn_One_Wheel_Handler>
        void SetTurnOneWheelHandler()
        {
            static_assert(is_base_of<TurnOneWheelHandler, Turn_One_Wheel_Handler>::value, "SetTurnOneWheelHandler called with wrong typename: must be derived from TurnOneWheelHandler");
            _turn_one_wheel_hander = make_unique<Turn_One_Wheel_Handler>(*this);
        }
        template <typename Forward_Handler>
        void SetForwardHandler()
        {
            static_assert(is_base_of<ForwardHandler, Forward_Handler>::value, "SetForwardHandler called with wrong typename: must be derived from ForwardHandler");
            _forward_handler = make_unique<Forward_Handler>(*this);
        }

    private:
        Debugger _func_debugger;

        void starting();

        unique_ptr<TurnHandler> _turn_handler;
        unique_ptr<TurnOneWheelHandler> _turn_one_wheel_hander;
        unique_ptr<ForwardHandler> _forward_handler;          
};



}

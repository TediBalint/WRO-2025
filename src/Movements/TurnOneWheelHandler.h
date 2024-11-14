#ifndef TURNONEWHEELHANDLER_H
#define TURNONEWHEELHANDLER_H

#include "Robot/Robot.h"  
#include "Robot/Sensors.h" 


namespace robot
{
    class Robot;

    class TurnOneWheelHandler
    {
        public:
            TurnOneWheelHandler(Robot& robot);
            virtual ~TurnOneWheelHandler() = default;

            void TurnLeftOneWheel(const int speed, const int degrees, const bool stop = true);
            void TurnRightOneWheel(const int speed, const int degrees, const bool stop = true);

            void TurnToAngleWithRightWheel(const int speed, const int angle, const bool stop = true);
            void TurnToAngleWithLeftWheel(const int speed, const int angle, const bool stop = true);

            void TurnToNextLeftAngleWithLeftWheel(const int speed, const int round_angle, const bool stop = true);
            void TurnToNextRightAngleWithLeftWheel(const int speed, const int round_angle, const bool stop = true);
            void TurnToNextLeftAngleWithRightWheel(const int speed, const int round_angle, const bool stop = true);
            void TurnToNextRightAngleWithRightWheel(const int speed, const int round_angle, const bool stop = true);
        protected:
            void turn_degrees_one_wheel(ev3fast::MediumMotor& motor, int speed, int degrees, const int motor_sign, const bool stop);
            int get_gyro_diff(const int target_angle, const int speed_sign, const int motor_sign) const;
            int get_target_angle(const int degrees, const int speed_sign, const int motor_sign) const;

            Robot& _robot;
        private:
            constexpr static int _LEFT_MOTOR_SIGN =  1;
            constexpr static int _RIGHT_MOTOR_SIGN = -1;
            void turn_degrees_stop_false(ev3fast::MediumMotor& motor, const int speed, const int degrees, const int speed_sign, const int motor_sign);
            virtual void turn_degrees_signed(ev3fast::MediumMotor& motor, const int speed, const int degrees, const int speed_sign, const int motor_sign) = 0;
            int prepare(int& speed, int& degrees);

    };
}

#endif // TURNONEWHEELHANDLER_H
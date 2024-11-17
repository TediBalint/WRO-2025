#ifndef FORWARDFUNCTIONCONTROL_H
#define FORWARDFUNCTIONCONTROL_H

#include "Movements/ForwardHandler.h"
#include "Robot/Robot.h"
#include "Math/Functions/FunctionHolder.h"

namespace robot
{
    class ForwardProportionalControl : public ForwardHandler
    {
        public:
            ForwardProportionalControl
            (
                Robot& robot, 
                MathFunctions::FunctionHolder& acceleration_motor_pos_function,
                MathFunctions::FunctionHolder& acceleration_gyro_angle_kp_function,
                MathFunctions::FunctionHolder& acceleration_gyro_rate_kp_function,
                double middle_gyro_kp,
                double middle_motor_kp,
                MathFunctions::FunctionHolder& deceleration_motor_pos_function,             
                MathFunctions::FunctionHolder& deceleration_gyro_angle_kp_function,  
                MathFunctions::FunctionHolder& deceleration_gyro_rate_kp_function
            );
            void Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle) override;
            void ForwardMiddle(int speed, double distance_cm, const int target_angle) override;
            void Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop) override;            
        private:
                MathFunctions::FunctionHolder& _acceleration_motor_pos_function;
                MathFunctions::FunctionHolder& _acceleration_gyro_angle_kp_function;
                MathFunctions::FunctionHolder& _acceleration_gyro_rate_kp_function;
                double _middle_gyro_kp;
                double _middle_motor_kp;
                MathFunctions::FunctionHolder& _deceleration_motor_pos_function;             
                MathFunctions::FunctionHolder& _deceleration_gyro_angle_kp_function;  
                MathFunctions::FunctionHolder& _deceleration_gyro_rate_kp_function;
    };
}

#endif // FORWARDFUNCTIONCONTROL_H
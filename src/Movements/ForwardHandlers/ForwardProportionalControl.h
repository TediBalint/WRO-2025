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
                const MathFunctions::FunctionHolder& acceleration_motor_pos_function,
                const MathFunctions::FunctionHolder& acceleration_gyro_angle_kp_function,
                const MathFunctions::FunctionHolder& acceleration_gyro_rate_kp_function,
                const double middle_gyro_kp,
                const double middle_motor_kp,
                const MathFunctions::FunctionHolder& deceleration_motor_pos_function,             
                const MathFunctions::FunctionHolder& deceleration_gyro_angle_kp_function,  
                const MathFunctions::FunctionHolder& deceleration_gyro_rate_kp_function
            );
            void Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle) override;
            void ForwardMiddle(int speed, double distance_cm, const int target_angle) override;
            void Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop) override;            
        private:
            constexpr static int _GYRO_CORRECTION_THRESHOLD = 5;
            
            const MathFunctions::FunctionHolder& _acceleration_motor_pos_function;
            const MathFunctions::FunctionHolder& _acceleration_gyro_angle_kp_function;
            const MathFunctions::FunctionHolder& _acceleration_gyro_rate_kp_function;
            const double _middle_gyro_kp;
            const double _middle_motor_kp;
            const MathFunctions::FunctionHolder& _deceleration_motor_pos_function;             
            const MathFunctions::FunctionHolder& _deceleration_gyro_angle_kp_function;  
            const MathFunctions::FunctionHolder& _deceleration_gyro_rate_kp_function;
            
            std::pair<int, int> get_accel_speeds(const int start_speed, const int max_speed, const MathFunctions::FunctionHolder& speed_func, const int gyro_correction, const int sign) const;
    };
}

#endif // FORWARDFUNCTIONCONTROL_H
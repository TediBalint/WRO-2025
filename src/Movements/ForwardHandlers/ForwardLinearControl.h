#ifndef FORWARDLINEARCONTROL_H
#define FORWARDLINEARCONTROL_H

#include <cmath>        
#include <utility>  
#include "Movements/ForwardHandler.h"
#include "Robot/Robot.h"
#include "Math/Functions/LinearFunction.h"

namespace robot
{
    class ForwardLinearControl : public ForwardHandler
    {
        public:
            ForwardLinearControl(Robot& robot);
            void Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle) override;
            void ForwardMiddle(int speed, double distance_cm, const int target_angle) override;
            void Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop) override;            
        private:
            std::pair<int, int> get_accel_speeds(const int start_speed, const int max_speed, MathFunctions::FunctionHolder& speed_func, const int gyro_correction, const int sign) const;
            constexpr static int _GYRO_CORRECTION_THRESHOLD = 5;
    };
}

#endif // FORWARDLINEARCONTROL_H

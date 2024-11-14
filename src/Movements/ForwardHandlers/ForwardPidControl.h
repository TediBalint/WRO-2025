#ifndef FORWDPIDCONTROL_H
#define FORWDPIDCONTROL_H

#include "Movements/ForwardHandler.h"
#include "Robot/Robot.h"

namespace robot
{
    class ForwardPIDControl : public ForwardHandler
    {
        public:
            ForwardPIDControl(Robot& robot);
            void Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle) override;
            void ForwardMiddle(int speed, double distance_cm, const int target_angle) override;
            void Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop) override;
    };
}

#endif // FORWDPIDCONTROL_H
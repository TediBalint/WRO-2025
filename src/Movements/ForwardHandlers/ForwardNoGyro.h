#ifndef FORWARDNOGYRO_H
#define FORWARDNOGYRO_H

#include "Robot/Robot.h"

namespace robot
{
    class ForwardNoGyro : public ForwardHandler
    {
        public:
            ForwardNoGyro(Robot& robot);
            void Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle) override;
            void ForwardMiddle(int speed, double distance_cm, const int target_angle) override;
            void Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop) override;             
        private:
    };
}

#endif // FORWARDNOGYRO_H
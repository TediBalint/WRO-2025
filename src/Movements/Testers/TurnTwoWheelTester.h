#ifndef TURNTWOWHEELTESTER_H
#define TURNTWOWHEELTESTER_H

#include "MovementTester.h"

namespace robot
{
    class TurnTwoWheelTester : public MovementTester
    {
        public:
            TurnTwoWheelTester(Robot& robot);
            void TestRandomAngles(const int speed, const int test_amount, const int interval_start, const int interval_end);
            void TestConstAngle(const int speed, const int angle,const int test_amount);
        private:
            void test_movement(const int speed) override;
            void test_angle(const int speed, const int angle);
    }; 
}

#endif // TURNTWOWHEELTESTER_H
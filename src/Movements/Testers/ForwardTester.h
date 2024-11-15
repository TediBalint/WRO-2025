#ifndef FORWARDTESTER_H
#define FORWARDTESTER_H

#include "MovementTester.h"
#include "Robot/Robot.h"

namespace robot
{
    class ForwardTester : public MovementTester
    {
        public:
            ForwardTester(Robot& robot);
            void TestConstDistance(const int speed, const double distance_cm, const int test_amount);
            void TestRandomDistances(const int speed, const double distance_cm, const int test_amount, const double interval_start, const double interval_end);
        private:
            void test_movement(const int speed) override;
            void test_forward_cm(const int speed, const double distance_cm, const int angle_offset = 0);
    };
}





#endif // FORWARDTESTER_H
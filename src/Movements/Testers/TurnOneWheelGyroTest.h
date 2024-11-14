#ifndef TURNONEWHEELGYROTEST_H
#define TURNONEWHEELGYROTEST_H

#include "MovementTester.h"
#include "Robot/Robot.h"

namespace robot
{
    class TurnOneWheelGyroTest : public MovementTester
    {
        public:
            TurnOneWheelGyroTest(Robot& robot);
        private:
            void test_movement(const int speed) override;
            void test_left_turn(const int speed);
            void test_right_turn(const int speed);
    };
}

#endif // !TURNONEWHEELGYROTEST_H

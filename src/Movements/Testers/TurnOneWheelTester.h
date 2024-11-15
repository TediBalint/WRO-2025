#ifndef TURNONEWHEELTESTER_H
#define TURNONEWHEELTESTER_H

#include "MovementTester.h"
#include "Robot/Robot.h"

namespace robot
{
    class TurnOneWheelTester : public MovementTester
    {
        public:
            constexpr static int _LEFT_MOTOR_TEST = 0;
            constexpr static int _RIGHT_MOTOR_TEST = 1;
            constexpr static int _BOTH_MOTORS_TEST = 2;

            TurnOneWheelTester(Robot& robot);
            void TestRandomAngles(const int speed, const int test_amount, const int motor, const int interval_start, const int interval_end);
            void TestConstAngle(const int speed, const int angle, const int test_amount, const int motor);
        private:
            void test_movement(const int speed) override;
            void test_angle(const int speed, const int angle, const int motor);
            void test_left_turn(const int speed, const int turn_amount);
            void test_right_turn(const int speed, const int turn_amount);

    };
}

#endif // TURNONEWHEELTESTER_H

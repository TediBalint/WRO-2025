#ifndef MOVEMENTTESTER_H
#define MOVEMENTTESTER_H

#include <string>
#include "Movements/Testers/MovementTestData.h"
#include "Robot/Robot.h"

namespace robot
{
    class MovementTester
    {
        public:
            MovementTester(Robot& robot);
            void Test(const int amount, const int speed);

        protected:
            const static std::string _HEADER_LINE;

            virtual void test_movement(const int speed) = 0;
            void finalize_test();

            Robot& _robot;
            MovementTestData _movement_test_data;

    };
}

#endif // !MOVEMENTTESTER_H

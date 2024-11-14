#ifndef MOVEMENTTESTDATA_H
#define MOVEMENTTESTDATA_H

#include <vector>
#include <utility>
#include "Robot/RobotData.h"
#include "Robot/Robot.h"

namespace robot
{
    class MovementTestData
    {
        public:
            void AddCurrentData(Robot& robot, RobotData target_data);
            void Print();
            void Debug(Robot& robot);
        private:
            std::vector<std::pair<RobotData, RobotData>> _data;
    };
}

#endif // MOVEMENTTESTDATA_H

#include "MovementTestData.h"

namespace Robot
{
    void MovementTestData::AddCurrentData(Robot &robot, RobotData target_data)
    {
        _data.emplace_back(target_data ,RobotData(robot));        
    }

    void MovementTestData::Print()
    {
        for (pair<RobotData, RobotData> data : _data)
        {
            data.first.Print();
            fprintf(stderr, ";");
            data.second.Print();
            fprintf(stderr, "\n");
        }
    }
    void MovementTestData::Debug(Robot& robot)
    {
        for (pair<RobotData, RobotData> data : _data)
        {
            data.first.Debug(robot);
            robot.DebugText(";");
            data.second.Debug(robot);
            robot.DebugText("\n");
        }
    }
}
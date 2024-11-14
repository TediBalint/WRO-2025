#include <fstream>
#include "RobotProgram.h"
#include "RobotFunctionFactory.h"

namespace robot
{
    void RobotProgram::Execute()
    {
        for (const auto& robo_func: _robot_funcs)
        {
            robo_func->Execute();
        }
        
    }
    RobotProgram::RobotProgram(const std::string &path)
    : _path(path)
    {
    }
    void RobotProgram::Parse()
    {
        std::ifstream _stream(_path);
        std::string line;
        while (getline(_stream, line))
        {
            _robot_funcs.push_back(RobotFunctionFactory::Create(line));
        }
    }
}

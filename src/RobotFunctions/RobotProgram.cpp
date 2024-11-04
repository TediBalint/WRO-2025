#include "RobotProgram.h"

namespace Robot
{
    void RobotProgram::Execute()
    {
        for (const auto& robo_func: _robot_funcs)
        {
            robo_func->Execute();
        }
        
    }
    RobotProgram::RobotProgram(const string &path)
    : _path(path)
    {
    }
    void RobotProgram::Parse()
    {
        ifstream _stream(_path);
        string line;
        while (getline(_stream, line))
        {
            _robot_funcs.push_back(RobotFunctionFactory::Create(line));
        }
    }
}
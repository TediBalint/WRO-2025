#ifndef ROBOTPROGRAM_H
#define ROBOTPROGRAM_H

#include <string>
#include <vector>
#include <memory>
#include "RobotFunction.h"

namespace robot
{
    class RobotProgram
    {
        public:
            void Execute();
            RobotProgram(const std::string& path);
        
        private:
            std::string _path;
            std::vector<std::unique_ptr<RobotFunction>> _robot_funcs;
            void Parse();
    };
}

#endif // !ROBOTPROGRAM_H

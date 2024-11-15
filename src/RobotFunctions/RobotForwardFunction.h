#ifndef ROBOTFORWARDFUNCTION_H
#define ROBOTFORWARDFUNCTION_H

#include <string>
#include "RobotFunctions/RobotFunction.h"

namespace robot
{
    class RobotForwardFunction : public RobotFunction
    {
        public:
            RobotForwardFunction(const std::string& func_string);
            void Execute() override;
    };
}

#endif // !ROBOTFORWARDFUNCTION_H

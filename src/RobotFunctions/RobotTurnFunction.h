#ifndef ROBOTTURNFUNCTION_H
#define ROBOTTURNFUNCTION_H

#include <string>
#include "RobotFunction.h"

namespace robot
{
    class RobotTurnFunction : public RobotFunction
    {
        public:
            RobotTurnFunction(const std::string& func_string);
            void Execute() override;
    };
}

#endif // !ROBOTTURNFUNCTION_H

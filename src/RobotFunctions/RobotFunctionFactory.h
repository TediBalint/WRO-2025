#ifndef ROBOTFUNCTIONFACTORY_H
#define ROBOTFUNCTIONFACTORY_H

#include <memory>
#include <unordered_map>
#include <string>
#include "RobotFunction.h"
#include <functional>

namespace robot
{
    class RobotFunctionFactory 
    {
        public:
            static void RegisterFuncs();
            static std::unique_ptr<RobotFunction> Create(const std::string& func_string);
        private:
            static std::unordered_map<std::string, std::function<std::unique_ptr<RobotFunction>(const std::string&)>>& GetRegistry();
            static void Register(const std::string& name, std::function<std::unique_ptr<RobotFunction>(const std::string&)> creator);
    };
}

#endif // !ROBOTFUNCTIONFACTORY_H
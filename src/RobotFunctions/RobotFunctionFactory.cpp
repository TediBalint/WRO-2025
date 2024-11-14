#include "RobotFunctionFactory.h"
#include "RobotTurnFunction.h"
#include "RobotForwardFunction.h"
#include <stdexcept>

namespace robot
{
    void RobotFunctionFactory::RegisterFuncs()
    {
        RobotFunctionFactory::Register("TurnLeft", [](const std::string& func_string) -> std::unique_ptr<RobotFunction> 
        {
            return std::make_unique<RobotTurnFunction>(func_string);
        });
        RobotFunctionFactory::Register("TurnRight", [](const std::string& func_string) -> std::unique_ptr<RobotFunction> 
        {
            return std::make_unique<RobotTurnFunction>(func_string);
        });
        RobotFunctionFactory::Register("TurnLeftOneWheel", [](const std::string& func_string) -> std::unique_ptr<RobotFunction> 
        {
            return std::make_unique<RobotTurnFunction>(func_string);
        });
        RobotFunctionFactory::Register("TurnRightOneWheel", [](const std::string& func_string) -> std::unique_ptr<RobotFunction> 
        {
            return std::make_unique<RobotTurnFunction>(func_string);
        });
        RobotFunctionFactory::Register("ForwardCm", [](const std::string& func_string) -> std::unique_ptr<RobotFunction> 
        {
            return std::make_unique<RobotForwardFunction>(func_string);
        });
        RobotFunctionFactory::Register("ForwardCmSnap", [](const std::string& func_string) -> std::unique_ptr<RobotFunction> 
        {
            return std::make_unique<RobotForwardFunction>(func_string);
        });
    }

    std::unique_ptr<RobotFunction> RobotFunctionFactory::Create(const std::string &func_string)
    {
        size_t pos = func_string.find('(');
        if (pos == std::string::npos) 
        {
            throw std::invalid_argument("In robot.cpp/RobotFunctionFactory RegisterFuncs, some func name is wrong (probably forgot to change it)\n");
        }
        std::string name = func_string.substr(0, pos);

        auto it = GetRegistry().find(name);
        if (it != GetRegistry().end()) {
            return (it->second)(func_string);
        }
        return nullptr;
    }

    std::unordered_map<std::string, std::function<std::unique_ptr<RobotFunction>(const std::string&)>>& RobotFunctionFactory::GetRegistry() 
    {
        static std::unordered_map<std::string, std::function<std::unique_ptr<RobotFunction>(const std::string&)>> registry;
        return registry;
    }
    void RobotFunctionFactory::Register(const std::string& name, std::function<std::unique_ptr<RobotFunction>(const std::string&)> creator) 
    {
        GetRegistry()[name] = creator;
    }
}
#include "RobotFunctionFactory.h"

namespace Robot
{
    void RobotFunctionFactory::RegisterFuncs()
    {
        RobotFunctionFactory::Register("TurnLeft", [](const string& func_string) -> unique_ptr<RobotFunction> 
        {
            return make_unique<TurnFunc>(func_string);
        });
        RobotFunctionFactory::Register("TurnRight", [](const string& func_string) -> unique_ptr<RobotFunction> 
        {
            return make_unique<TurnFunc>(func_string);
        });
        RobotFunctionFactory::Register("TurnLeftOneWheel", [](const string& func_string) -> unique_ptr<RobotFunction> 
        {
            return make_unique<TurnFunc>(func_string);
        });
        RobotFunctionFactory::Register("TurnRightOneWheel", [](const string& func_string) -> unique_ptr<RobotFunction> 
        {
            return make_unique<TurnFunc>(func_string);
        });
        RobotFunctionFactory::Register("ForwardCm", [](const string& func_string) -> unique_ptr<RobotFunction> 
        {
            return make_unique<ForwardCmGyroFunc>(func_string);
        });
        RobotFunctionFactory::Register("ForwardCmSnap", [](const string& func_string) -> unique_ptr<RobotFunction> 
        {
            return make_unique<ForwardCmGyroFunc>(func_string);
        });
    }

    unique_ptr<RobotFunction> RobotFunctionFactory::Create(const string &func_string)
    {
        size_t pos = func_string.find('(');
        if (pos == string::npos) 
        {
            throw invalid_argument("In robot.cpp/RobotFunctionFactory RegisterFuncs, some func name is wrong (probably forgot to change it)\n");
        }
        string name = func_string.substr(0, pos);

        auto it = GetRegistry().find(name);
        if (it != GetRegistry().end()) {
            return (it->second)(func_string);
        }
        return nullptr;
    }

    unordered_map<string, function<unique_ptr<RobotFunction>(const string&)>>& RobotFunctionFactory::GetRegistry() 
    {
        static unordered_map<string, function<unique_ptr<RobotFunction>(const string&)>> registry;
        return registry;
    }
    void RobotFunctionFactory::Register(const string& name, function<unique_ptr<RobotFunction>(const string&)> creator) 
    {
        GetRegistry()[name] = creator;
    }
}
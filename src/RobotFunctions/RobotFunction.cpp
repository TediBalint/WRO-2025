#include "RobotFunction.h"
#include "EV3Fast/Funcs.h"
#include <sstream>
#include <algorithm>

namespace robot
{
    RobotFunction::RobotFunction(const std::string &func_string)
    {
        Parse(func_string);
    }
    RobotFunction::RobotFunction(const std::string &func, const std::vector<int> &params)
    : _func(func), _params(params)
    {
    }
    std::string RobotFunction::To_String()
    {
        return _func + "(" + ev3fast::join(_params, ",") + ")";
    }
    void RobotFunction::Parse(const std::string &func_string)
    {
        size_t start_pos = func_string.find('(');
        size_t end_pos = func_string.find(')');
        _func = func_string.substr(0, start_pos);

        std::string params_str = func_string.substr(start_pos + 1, end_pos - start_pos - 1);

        params_str.erase(std::remove(params_str.begin(), params_str.end(), ' '), params_str.end());

        std::stringstream ss(params_str);
        std::string param;
        while (getline(ss, param, ',')) 
        {
            _params.push_back(stoi(param));
        }
    }
}
#include "RobotFunction.h"

namespace Robot
{
    RobotFunction::RobotFunction(const string &func_string)
    {
        Parse(func_string);
    }
    RobotFunction::RobotFunction(const string &func, const vector<int> &params)
    : _func(func), _params(params)
    {
    }
    string RobotFunction::To_String()
    {
        return _func + "(" + join(_params, ",") + ")";
    }
    void RobotFunction::Parse(const string &func_string)
    {
        size_t start_pos = func_string.find('(');
        size_t end_pos = func_string.find(')');
        
        _func = func_string.substr(0, start_pos);

        string params_str = func_string.substr(start_pos + 1, end_pos - start_pos - 1);

        params_str.erase(remove(params_str.begin(), params_str.end(), ' '), params_str.end());

        stringstream ss(params_str);
        string param;
        while (getline(ss, param, ',')) 
        {
            _params.push_back(stoi(param));
        }
    }
}
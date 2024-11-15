#include "FuzzyControl.h"
#include "EV3Fast/Cache.h"
#include "EV3Fast/Funcs.h"
#include <string>          
#include <vector>           
#include <fstream>          
#include <iostream>         

namespace MotorControl
{
    const std::string FuzzyControl::FUZZY_DIR_BASE = "FUZZY_CACHE";

    FuzzyControl::FuzzyControl(const std::string &file_name)
    {
        read_file(ev3fast::Cache::CACHE_DIR_BASE + "/" + FUZZY_DIR_BASE + "/" + file_name);
    }

    FuzzyControl::FuzzyControl(const std::vector<int> &values)
    : _values(values)
    {
    }

    double FuzzyControl::GetCorrection(const int measured_value) const
    {
        if(measured_value >= 0)
        {
            return _values[measured_value];
        }
        return -_values[-measured_value];
    }
    void FuzzyControl::read_file(const std::string &file_path)
    {
        std::ifstream stream(file_path);
        if(!stream.is_open())
        {
            fprintf(stderr, "WARNING: could not find FUZZY_CONTROL_CACHE in: %s\n", (file_path).c_str());
            return;
        }
        std::string text;
        while (getline(stream, text))
        {
            std::vector<std::string> _split = ev3fast::split(text, ';');
            const int value = std::stoi(_split[0]);
            const int index = std::stoi(_split[1]);
            
            if(index >= _values.size())
            {
                _values.resize(index - _values.size() + 1);
            }
            _values[index] = value;
        }
    }
}

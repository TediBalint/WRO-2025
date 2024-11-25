#include "ForwardHandlerSetting.h"
#include "EV3Fast/Funcs.h"

namespace robot
{
    ForwardHandlerSetting::ForwardHandlerSetting(std::string file_name)
    {
        load_from_file(file_name);
    }

    void ForwardHandlerSetting::SaveToFile(std::string file_name)
    {
        std::ofstream out_file(file_name);
        out_file << to_string();  
        out_file.close();
    }

    void ForwardHandlerSetting::load_from_file(std::string file_name)
    {
        std::ifstream save_file(file_name);
        _start_speed = extract_data<int>(save_file);
        _slow_speed = extract_data<int>(save_file);
        _stop_cm = extract_data<double>(save_file);
        _ideal_distance = extract_data<double>(save_file);
        _acel_decel_ratio = extract_data<double>(save_file);
    }
    std::string ForwardHandlerSetting::to_string() const 
    {
        return string_from_pair_vector
        ({
            {"start_speed", _start_speed},
            {"slow_speed", _slow_speed},
            {"stop_cm", _stop_cm},
            {"ideal_distance", _ideal_distance},
            {"acel_decel_ratio", _acel_decel_ratio},
        })
    }

    std::string ForwardHandlerSetting::string_from_pair_vector(std::vector<std::pair<std::string, int>> v_pair) const
    {
        std::stringstream s;
        for(const std::pair<string, int>& p: v_pair)
        {
            s << p.first << ":" << p.second;
        }
        std::string out_s;
        s >> out_s;
        return out_s;
    }

}
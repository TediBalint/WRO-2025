#ifndef SENSOR_H
#define SENSOR_H

#include <string>
#include <vector>
#include <unordered_map>
#include <stdexcept>
#include <utility>
#include <fcntl.h>     
#include <unistd.h>   
#include <cstring>     

#include "EV3Fast/Device.h"    

namespace ev3fast
{
    class Sensor : public Device
    {    

    protected:
        std::string _port;

        int _fd_bin_data;
        int _fd_bin_data_format;
        int _fd_command;
        int _fd_decimals;
        int _fd_mode;
        int _fd_num_values;
        int _fd_units;
        
        std::string _modes;
        std::string _currentMode;
        std::string _bin_data_format_mode;
        std::string _decimals_mode;
        std::string _num_values_mode;
        std::string _units_mode;

        int _decimals;
        int _num_values;
        std::string _units;
        std::string _bin_data_format;       

        void pre_read() override; 
    public:
        static constexpr char EV3_TOUCH[]      = "lego-ev3-touch";
        static constexpr char EV3_COLOR[]      = "lego-ev3-color";
        static constexpr char EV3_ULTRASONIC[] = "lego-ev3-us";
        static constexpr char EV3_GYRO[]       = "lego-ev3-gyro";
        static constexpr char EV3_INFRARED[]   = "lego-ev3-ir";
        
        static const std::unordered_map<std::string, std::pair<int, std::string>> _BYTES_FMT; 

        Sensor(const std::string& port, const std::string& driver_name);
        ~Sensor() override;
        std::vector<char> get_bin_data(const std::string& format = "");
        std::string get_bin_data_format();

        Sensor& set_command(const char* command);
        std::string get_commands() const;

        int get_decimals();  

        std::string get_mode() const;
        Sensor& set_mode(const char* command);

        int get_num_values();
        std::string get_units();
        std::string get_value(int n = 0);

        int get_int_value();
        float get_float_value();
        void ensure_mode(const char* mode);
    };
}

#endif // !SENSOR_H

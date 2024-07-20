#pragma once

#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>
#include <algorithm>
#include <unordered_map>
#include <unistd.h>  
#include <utility>
#include <fcntl.h>

namespace ev3fast{

    

constexpr char INPUT_1[]  = "ev3-ports:in1";  //!< Sensor port 1
constexpr char INPUT_2[]  = "ev3-ports:in2";  //!< Sensor port 2
constexpr char INPUT_3[]  = "ev3-ports:in3";  //!< Sensor port 3
constexpr char INPUT_4[]  = "ev3-ports:in4";  //!< Sensor port 4

constexpr char OUTPUT_A[] = "ev3-ports:outA"; //!< Motor port A
constexpr char OUTPUT_B[] = "ev3-ports:outB"; //!< Motor port B
constexpr char OUTPUT_C[] = "ev3-ports:outC"; //!< Motor port C
constexpr char OUTPUT_D[] = "ev3-ports:outD"; //!< Motor port D

std::string rstrip(const std::string& str) 
{
    auto end = str.find_last_not_of(" \t\n\r\f\v");
    if (end == std::string::npos) {
        return "";
    }
    return str.substr(0, end + 1);
}
std::string get_file_content(std::string& filePath)
{
    std::ifstream _stream(filePath);
    std::stringstream buffer;
    buffer << _stream.rdbuf();
    std::string file_content = buffer.str();
    _stream.close(); // might be error here
    return file_content;
}

class Sensor
{
    static constexpr char ev3_touch[]      = "lego-ev3-touch";
    static constexpr char ev3_color[]      = "lego-ev3-color";
    static constexpr char ev3_ultrasonic[] = "lego-ev3-us";
    static constexpr char ev3_gyro[]       = "lego-ev3-gyro";
    static constexpr char ev3_infrared[]   = "lego-ev3-ir";

    /*
    static constexpr char nxt_touch[]      = "lego-nxt-touch";
    static constexpr char nxt_light[]      = "lego-nxt-light";
    static constexpr char nxt_sound[]      = "lego-nxt-sound";
    static constexpr char nxt_ultrasonic[] = "lego-nxt-us";
    static constexpr char nxt_i2c_sensor[] = "nxt-i2c-sensor";
    static constexpr char nxt_analog[]     = "nxt-analog";*/

    static constexpr char DIRECTORY_BASE[] = "/sys/class/lego-sensor/sensor";

    const std::vector<std::pair<std::string&, int>> _PRE_OPENS = {
        {"bin_data", O_RDONLY},
        {"bin_data_format", O_RDONLY},
        {"command", O_WRONLY},
        {"decimals", O_RDONLY},
        {"mode", O_RDWR},
        {"num_values", O_RDONLY},
        {"units", O_RDONLY}
    };
    
    const std::map<std::string, std::pair<int, std::string>> BYTES_FMT = {
        {"u8",     {1, "<B"}},
        {"s8",     {1, "<b"}},
        {"u16",    {2, "<H"}},
        {"s16",    {2, "<h"}},
        {"s16_be", {2, ">h"}},
        {"s32",    {4, "<i"}},
        {"float",  {4, "<f"}}
    };

    private:
        void pre_open();
        void pre_read();
        std::string get_pre_read_string(std::string attr_name) const;
    
    protected:
        std::unordered_map<std::string, int> _fd;
        
        std::string _address;
        std::string _driver_name;
        std::string _modes;

        std::string _directory;
        std::string _currentMode;
        std::string _bin_data_format_mode;
        std::string _decimals_mode;
        std::string _num_values_mode;
        std::string _units_mode;

        int _decimals;
        int _num_values;
        int _units;
        std::string _bin_data_format;
        
        void writeString(std::string& path, const char* c_string);
        std::string readString(int fd, size_t size) const;
        
    public:
        Sensor(std::string port);
        ~Sensor();

        std::vector<char>& get_bin_data() const;
        std::string get_bin_data_format() const;

        Sensor& set_command(const char* command);
        std::string get_commands() const;

        int get_decimals() const;  

        std::string get_mode() const;
        Sensor& set_mode(const char* command);

        int Sensor::get_num_values() const;
        std::string get_units() const;
        std::string get_value(int n = 0) const;
}    
    

}
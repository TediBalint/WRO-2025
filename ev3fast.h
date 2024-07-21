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
    private:
        void pre_open();
        void pre_read();
        std::string get_pre_read_string(std::string attr_name) const;
    
    protected:
        static const std::string _DIRVER_NAME;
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
        

        static constexpr char EV3_TOUCH[]      = "lego-ev3-touch";
        static constexpr char EV3_COLOR[]      = "lego-ev3-color";
        static constexpr char EV3_ULTRASONIC[] = "lego-ev3-us";
        static constexpr char EV3_GYRO[]       = "lego-ev3-gyro";
        static constexpr char EV3_INFRARED[]   = "lego-ev3-ir";

        static constexpr char DIRECTORY_BASE[] = "/sys/class/lego-sensor/sensor";
        
        static const std::vector<std::pair<std::string, int>> _PRE_OPENS;    
        static const std::unordered_map<std::string, std::pair<int, std::string>> _BYTES_FMT; 

        Sensor(const std::string& port);
        ~Sensor();

        std::vector<char> get_bin_data(const std::string& format = "") const;
        std::string get_bin_data_format() const;

        Sensor& set_command(const char* command);
        std::string get_commands() const;

        int get_decimals() const;  

        std::string get_mode() const;
        Sensor& set_mode(const char* command);

        int Sensor::get_num_values() const;
        std::string get_units() const;
        std::string get_value(int n = 0) const;

        int get_int_value() const;
        float get_float_value() const;
}    
    
class GyroSensor : public Sensor {

    protected:
        static const std::string _DIRVER_NAME;
    public:
        static constexpr char MODE_GYRO_ANG[] = "GYRO-ANG";
        static constexpr char MODE_GYRO_CAL[] = "GYRO-CAL";
        static constexpr char MODE_GYRO_FAS[] = "GYRO-FAS";
        static constexpr char MODE_GYRO_G_A[] = "GYRO-G&A";
        static constexpr char MODE_GYRO_RATE[] = "GYRO-RATE";
        static constexpr char MODE_TILT_ANG[] = "TILT-ANGLE";
        static constexpr char MODE_TILT_RATE[] = "TILT-RATE";

        GyroSensor(const std::string& port);

        // Additional methods specific to GyroSensor
        void calibrate();
        std::vector<float> get_angular_velocity() const;
    }

}
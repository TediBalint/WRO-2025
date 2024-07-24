#include "ev3fast.h"

#include <string>
#include <cstring>
#include <sstream>
#include <iostream>
#include <fstream> 
#include <utility>
#include <mutex>
#include <chrono>
#include <stdexcept>
#include <dirent.h>
#include <cstdlib>

#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <stdlib.h>
#include <errno.h>

#ifndef NO_LINUX_HEADERS
#  include <linux/fb.h>
#  include <linux/input.h>
#endif

namespace ev3fast
{

#pragma region Other Funcs
    std::string rstrip(const std::string& str) 
    {
        auto end = str.find_last_not_of(" \t\n\r\f\v");
        if (end == std::string::npos) 
        {
            return "";
        }
        return str.substr(0, end + 1);
    }
    char* rstrip(const char * str)
    {
        size_t end = strlen(str); - 1;
        while (end >= 0 && isspace(static_cast<unsigned char>(str[end]))) 
        {
            if (end == 0) break;  // Prevent underflow for size_t
            --end;
        }
        char* new_str = new char[end + 2];  // +1 for null terminator
        strncpy(new_str, str, end + 1);
        new_str[end + 1] = '\0';  // Null-terminate the new string

        return new_str;
    }
    std::string get_file_content(const std::string &filePath)
    {
        std::ifstream _stream(filePath);
        std::stringstream buffer;
        buffer << _stream.rdbuf();
        std::string file_content = buffer.str();
        return file_content;
    }
    void sleep(const int time) 
    {
        usleep(time * 1000000);
    } 
    void sleep(const double time) 
    {
        usleep(time * 1000000);
    } 
    std::string get_memory_usage() 
    {
        std::ifstream procStatus("/proc/self/status");
        std::string line;
        while (std::getline(procStatus, line)) 
        {

            if (line.compare(0, 6, "VmRSS:") == 0) 
            {
                return line;
            }
        }
    }
    std::string get_total_memory() 
    {
        std::ifstream memInfo("/proc/meminfo");
        std::string line;
        
        while (std::getline(memInfo, line)) {
            if (line.compare(0, 9, "MemTotal:") == 0) 
            {
                return line;
            }
        }
    }
    std::string get_cpu_info() 
    {
        std::ifstream cpuInfoFile("/proc/cpuinfo");
        std::stringstream cpuInfoStream;
        cpuInfoStream << cpuInfoFile.rdbuf(); 
        return cpuInfoStream.str();
    }

#pragma endregion
#pragma region Constants
    static const int bits_per_long = sizeof(long) * 8;

    const std::vector<std::pair<std::string, int>> _sensor_pre_opens = 
    {
        {"bin_data", O_RDONLY},
        {"bin_data_format", O_RDONLY},
        {"command", O_WRONLY},
        {"decimals", O_RDONLY},
        {"mode", O_RDWR},
        {"num_values", O_RDONLY},
        {"units", O_RDONLY}
    };
    const std::vector<std::pair<std::string, int>> _motor_pre_opens = {
        {"command", O_WRONLY},
        {"duty_cycle", O_RDONLY},
        {"duty_cycle_sp", O_RDWR},
        {"polarity", O_RDWR},
        // {"position", O_RDWR},
        {"position_sp", O_RDWR},
        {"ramp_down_sp", O_RDWR},
        {"ramp_up_sp", O_RDWR},
        {"speed", O_RDONLY},
        {"speed_sp", O_RDWR},
        {"state", O_RDONLY},
        {"stop_action", O_RDWR},
        {"time_sp", O_RDWR}
    };
    const std::vector<std::pair<std::string, int>> _led_pre_opens
    {
        {"max_brightness", O_RDONLY},
        {"brightness", O_RDWR},
        {"trigger", O_RDWR},
        // {"delay_on ", O_RDWR},
        // {"delay_off ", O_RDWR},
    };
    const std::vector<std::pair<std::string, int>> _power_supply_pre_opens
    {
        {"current_now", O_RDONLY},
        {"voltage_now", O_RDONLY},
        {"voltage_max_design", O_RDONLY},
        {"voltage_min_design", O_RDONLY},
        {"technology", O_RDONLY},
        {"type", O_RDONLY},
    };
#pragma endregion
#pragma region Device

    Device::Device(const std::string& port, const std::string& dir_base, const std::string& driver_name, const std::vector<std::pair<std::string, int>>& pre_opens)
    : _DIRECTORY_BASE(dir_base),  
      _DRIVER_NAME(driver_name),
      _PRE_OPENS(pre_opens)  
    {
        connect(port);
        pre_open();
        pre_read();
    }
    Device::Device(const std::string& name, const std::string& dir_base, const std::string& driver_name, const std::vector<std::pair<std::string, int>>& pre_opens, const std::map<std::string, std::set<std::string>> &match)
        : 
        _DIRECTORY_BASE(dir_base),  
      _DRIVER_NAME(driver_name),
      _PRE_OPENS(pre_opens)  
    {
        connect(_DIRECTORY_BASE, name, match);
        pre_open();
        // pre_read();
    }
    Device::Device(const std::string &directory, const std::string &driver_name, const std::vector<std::pair<std::string, int>> &pre_opens) : 
    _directory(directory),
    _DRIVER_NAME(driver_name),
    _PRE_OPENS(pre_opens)
    {
        pre_open();
        pre_read();
    }
    Device::~Device()
    {
        for (auto& pair : _fd) {
            close(pair.second);
        }
    }
    void Device::connect(const std::string &port)
    {
        for (int i = 0; i < 10; i++)
        {
            std::string directory = _DIRECTORY_BASE + std::to_string(i) + '/';
            if(!port.empty())
            {
                try
                {
                    if (get_file_content(directory + "address").find(port) != std::string::npos)
                    {
                        _directory = directory;
                        break;
                    }
                }
                catch (const std::exception& e) 
                {  
                    std::cerr << "Exception caught: " << e.what() << std::endl;
                }                
            }
            else
            {
                // could implement getting sensor based on driver_name
                throw std::runtime_error("Port not set for a sensor");
            }
        }
    }
    void Device::connect(const std::string &dir,const std::string &pattern,const std::map<std::string, std::set<std::string>> &match) noexcept
    {
        using namespace std;

        const size_t pattern_length = pattern.length();

        struct dirent *dp;
        DIR *dfd;

        if ((dfd = opendir(dir.c_str())) != nullptr) {
            while ((dp = readdir(dfd)) != nullptr) {
                if (strncmp(dp->d_name, pattern.c_str(), pattern_length)==0) {
                    try {
                        _directory = dir + dp->d_name + '/';
                        fprintf(stderr, "%s\n\n", _directory.c_str());
                        bool bMatch = true;
                        for (auto &m : match) {
                            const auto &attribute = m.first;
                            const auto &matches   = m.second;
                            
                            const auto strValue   = get_file_content(attribute);
                            

                            if (!matches.empty() && !matches.begin()->empty() &&
                                    (matches.find(strValue) == matches.end()))
                            {
                                bMatch = false;
                                break;
                            }
                        }

                        if (bMatch) {
                            closedir(dfd);
                            return;
                        }
                        
                    } 
                    catch (const std::exception& e) 
                    {  
                        std::cerr << "Exception caught: " << e.what() << std::endl;
                    } 

                    // _directory.clear();
                }
            }
            // fprintf(stderr, "1");
            closedir(dfd);
            // fprintf(stderr, "2");

        }
    }
    void Device::pre_open()
    {
        for (const auto& _pre_open : _PRE_OPENS)
        {
            std::string full_path = _directory + _pre_open.first;
            int fd = open(full_path.c_str(), _pre_open.second);
            if (fd == -1){
                std::cerr << "Error opening file: " << full_path << '\n';
                continue;
            }
            _fd[_pre_open.first] = fd;
        }
    }
    void Device::pre_read()
    {
        _address = get_pre_read_string("address");
        _driver_name = get_pre_read_string("driver_name");
    }
    std::string Device::get_pre_read_string(const std::string& attr_name) const
    {
        std::string line;
        std::ifstream _stream(_directory + attr_name);  
        std::getline(_stream, line);
        _stream.close();
        return rstrip(line);
    }
    int Device::get_pre_read_int(const std::string &attr_name) const
    {
        std::string value = get_pre_read_string(attr_name);
        if(value.empty())
        {
            return 0;
        }
        return std::stoi(value);
    }
    void Device::writeString(const std::string& attr_name, const char* c_string)
    {
        write(_fd.find(attr_name)->second, c_string, strlen(c_string));
    }
    void Device::writeString(const int fd, const char* c_string)
    {
        write(fd, c_string, strlen(c_string));
    }
   
    std::string Device::readString(int fd, size_t size) const
    {
        char* buffer = new char[size + 1];
        ssize_t bytesRead = read(fd, buffer, size);
        if (bytesRead < 0) {
            delete[] buffer;
            return "1000000"; // could check error instead but this is quicker
        }
        buffer[bytesRead] = '\0';  // Null-terminate the string
        std::string result(buffer);
        delete[] buffer;
        return result;
    }
    char* Device::read_c_string(int fd, size_t size) const
    {
        char* buffer = new char[size];
        read(fd, buffer, size);
        return buffer;
    }


#pragma endregion
#pragma region Base Sensor
    constexpr char Sensor::EV3_TOUCH[];
    constexpr char Sensor::EV3_COLOR[];
    constexpr char Sensor::EV3_ULTRASONIC[];
    constexpr char Sensor::EV3_GYRO[];
    constexpr char Sensor::EV3_INFRARED[];

    

    const std::unordered_map<std::string, std::pair<int, std::string>> Sensor::_BYTES_FMT = 
    {
        {"u8",     {1, "<B"}},
        {"s8",     {1, "<b"}},
        {"u16",    {2, "<H"}},
        {"s16",    {2, "<h"}},
        {"s16_be", {2, ">h"}},
        {"s32",    {4, "<i"}},
        {"float",  {4, "<f"}}
    };

    void Sensor::pre_read()
    {
        Device::pre_read();
        _modes = get_pre_read_string("modes");
    }
    Sensor::Sensor(const std::string &port, const std::string& driver_name) : Device(port, "/sys/class/lego-sensor/sensor", driver_name, _sensor_pre_opens)
    {
        _currentMode = get_file_content(_directory + "mode");
    }
    
    std::vector<char> Sensor::get_bin_data(const std::string& format)
    {
        int value_size = Sensor::_BYTES_FMT.find(get_bin_data_format())->second.first;
        int num_bytes = get_num_values() * value_size;
        std::vector<char> buffer(num_bytes);
        read(_fd.find("bin_data")->second, buffer.data(), num_bytes);
        if(!format.empty())
        {
            throw std::logic_error("get_bind_data format handling NOT implemented yet"); 
        }
        return buffer;
    }
    std::string Sensor::get_bin_data_format()
    {
        if(_bin_data_format_mode != _currentMode)
        {
            int fd = _fd.find("bin_data_format")->second;
            lseek(fd, 0, SEEK_SET);
            _bin_data_format = rstrip(readString(fd, 100));
            _bin_data_format_mode = _currentMode;
        }
        return _bin_data_format;
    }
    Sensor& Sensor::set_command(const char* command)
    {
        writeString("command", command);
        return *this;
    }
    std::string Sensor::get_commands() const
    {
        return rstrip(get_file_content(_directory + "commands"));
    }
    int Sensor::get_decimals() 
    {
        if(_decimals_mode != _currentMode)
        {
            int fd = _fd.find("decimals")->second;
            lseek(fd, 0, SEEK_SET);
            _decimals = std::stoi(readString(fd, 10));
            _decimals_mode = _currentMode;
        }
        return _decimals;
    }
    std::string Sensor::get_mode() const
    {
        return rstrip(_currentMode);
    }
    Sensor& Sensor::set_mode(const char* mode)
    {
        if(_currentMode != mode)
        {
            writeString("mode", mode);
            _currentMode = mode;
        }
        return *this;
    }
    int Sensor::get_num_values()
    {
        if(_num_values_mode != _currentMode)
        {
            int fd = _fd.find("num_values")->second;
            lseek(fd, 0, SEEK_SET);
            _num_values = std::stoi(rstrip(readString(fd, 10)));
            _num_values_mode = _currentMode;
        }
        return _num_values;
    }
    std::string Sensor::get_units()
    {
        if(_units_mode != _currentMode)
        {
            int fd = _fd.find("units")->second; // maybe lseek in num_values?
            lseek(fd, 0, SEEK_SET);
            _units = rstrip(readString(fd, 10));
            _units_mode = _currentMode;
        }
        return _units;
    }
    std::string Sensor::get_value(int n)
    {
        int value_size = _BYTES_FMT.find(get_bin_data_format())->second.first;
        int fd = _fd.find("bin_data")->second;
        int startByte = n * value_size;
        lseek(fd, startByte, SEEK_SET);
        int endByte = startByte + value_size;
        // Assume binary format is same as size of values
        return readString(fd, endByte - startByte);
    }

    // only works if num format is correct
    int Sensor::get_int_value() 
    {
        return std::stoi(get_value());
    }

    // only works if num format is correct
    float Sensor::get_float_value() 
    {
        return stof(get_value());
    }
    void Sensor::ensure_mode(const char* mode)
    {
        if(_currentMode.c_str() != mode)
        {
            set_mode(mode);
        }
    }

#pragma endregion
#pragma region GyroSensor
    constexpr char GyroSensor::MODE_GYRO_ANG[];
    constexpr char GyroSensor::MODE_GYRO_CAL[];
    constexpr char GyroSensor::MODE_GYRO_FAS[];
    constexpr char GyroSensor::MODE_GYRO_G_A[];
    constexpr char GyroSensor::MODE_GYRO_RATE[];
    constexpr char GyroSensor::MODE_TILT_ANG[];
    constexpr char GyroSensor::MODE_TILT_RATE[];

    // IMPORTANT to ensure before that mode is MODE_GYRO_ANG
    GyroSensor::GyroSensor(const std::string& port) : Sensor(port, "lego-ev3-gyro")
    {
        calibrate_angle();
    }
    int16_t GyroSensor::get_angle() const 
    {
        int fd = _fd.find("bin_data")->second;
        lseek(fd, 0, SEEK_SET);
        int16_t value;
        read(fd, &value, sizeof(value));
        return value;
    }

    // IMPORTANT to ensure before that mode is MODE_GYRO_RATE
    int16_t GyroSensor::get_rate() const 
    {
        int fd = _fd.find("bin_data")->second;
        lseek(fd, 0, SEEK_SET);
        int16_t value;
        read(fd, &value, sizeof(value));
        return value;
    }

    // IMPORTANT to ensure before that mode is MODE_GYRO_G_A
    std::pair<int16_t, int16_t> GyroSensor::get_angle_and_rate() const 
    {
        int fd = _fd.find("bin_data")->second;
        lseek(fd, 0, SEEK_SET);
        uint8_t buffer[4];
        std::pair<int16_t, int16_t> outPut;
        read(fd, buffer, sizeof(buffer));
        std::memcpy(&outPut.first, buffer, sizeof(outPut.first));
        std::memcpy(&outPut.second, buffer + sizeof(outPut.first), sizeof(outPut.second));
        return outPut;
    }
    // Calibrates for angle mode
    void GyroSensor::calibrate_angle()
    {
        ensure_mode(MODE_GYRO_RATE);
        ensure_mode(MODE_GYRO_ANG);
        sleep(1.5);
    }
#pragma endregion
#pragma region ColorSensor

    constexpr char ColorSensor::MODE_COL_REFLECT[];
    constexpr char ColorSensor::MODE_COL_AMBIENT[];
    constexpr char ColorSensor::MODE_COL_COLOR[];
    constexpr char ColorSensor::MODE_REF_RAW[];
    constexpr char ColorSensor::MODE_RGB_RAW[];

    constexpr int ColorSensor::COLOR_NOCOLOR;
    constexpr int ColorSensor::COLOR_BLACK;
    constexpr int ColorSensor::COLOR_BLUE;
    constexpr int ColorSensor::COLOR_GREEN;
    constexpr int ColorSensor::COLOR_YELLOW;
    constexpr int ColorSensor::COLOR_RED;
    constexpr int ColorSensor::COLOR_WHITE;
    constexpr int ColorSensor::COLOR_BROWN;

    const std::array<std::string, 8> ColorSensor::COLORS = 
    {
        "NoColor",
        "Black",
        "Blue",
        "Green",
        "Yellow",
        "Red",
        "White",
        "Brown"
    };

    ColorSensor::ColorSensor(const std::string &port) : Sensor(port, "lego-ev3-color")
    {
        _red_max = 300;
        _green_max = 300;
        _blue_max = 300;
    }
    // ENSURE SENSOR IS IN CORRECT MODE BEFORE CALLING
    //
    // this method can replace reflected_light_intensity, ambient_light_intensity and color properties of ev3fast.py 
    // however before calling you have to make sure you set the _mode attribute of the colorsensor to the correct value
    // advantage is that this is lower level, you dont have to call ensure_mode before every call of get_color_value(), just once
    //
    // reflected_light_intensity -> MODE_COL_REFLECT
    // ambient_light_intensity -> MODE_COL_AMBIENT
    // color -> MODE_COL_COLOR
    int8_t ColorSensor::get_color_value() const
    {
        int fd = _fd.find("bin_data")->second;
        lseek(fd, 0, SEEK_SET);
        int8_t data;
        read(fd, &data, sizeof(data));
        return data;
    }
    int8_t ColorSensor::get_reflected_light_intensity()
    {
        ensure_mode(MODE_COL_REFLECT);
        return get_color_value();
    }
    int8_t ColorSensor::get_ambient_light_intensity()
    {
        ensure_mode(MODE_COL_AMBIENT);
        return get_color_value();
    }
    int8_t ColorSensor::get_color()
    {
        ensure_mode(MODE_COL_COLOR);
        return get_color_value();
    }
    std::string ColorSensor::get_color_name()
    {
        return COLORS[int(get_color())];
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t *ColorSensor::get_raw_data() const
    {
        int16_t* outPut = new int16_t[3];
        int fd = _fd.find("bin_data")->second;
        lseek(fd, 0, SEEK_SET);
        uint8_t buffer[6];
        read(fd, &buffer, sizeof(buffer));
        for (int i = 0; i < 3; i++)
        {
            std::memcpy(&outPut[i], buffer + sizeof(outPut[0]) * i, sizeof(outPut[i]));
        }
        return outPut;
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t *ColorSensor::get_rgb() const
    {
        int16_t* outPut = get_raw_data();
        outPut[0] = outPut[0] * 255 / _red_max;
        outPut[1] = outPut[1] * 255 / _green_max;
        outPut[2] = outPut[2] * 255 / _blue_max;
        return outPut;
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t ColorSensor::get_red() const
    {
        int16_t red;
        int fd = _fd.find("bin_data")->second;
        lseek(fd, 0, SEEK_SET);
        read(fd, &red, sizeof(red));
        return red;
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t ColorSensor::get_green() const
    {
        int16_t green;
        int fd = _fd.find("bin_data")->second;
        lseek(fd, 2, SEEK_SET);
        read(fd, &green, sizeof(green));
        return green;
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t ColorSensor::get_blue() const
    {
        int16_t blue;
        int fd = _fd.find("bin_data")->second;
        lseek(fd, 4, SEEK_SET);
        read(fd, &blue, sizeof(blue));
        return blue;
    }
    void ColorSensor::calibrate_white()
    {
        int16_t* raw = get_raw_data();
        _red_max = raw[0];
        _green_max = raw[1];
        _blue_max = raw[2];
    }

#pragma endregion
#pragma region Motor

    constexpr char Motor::COMMAND_RESET[];
    constexpr char Motor::COMMAND_RUN_DIRECT[];
    constexpr char Motor::COMMAND_RUN_FOREVER[];
    constexpr char Motor::COMMAND_RUN_TIMED[];
    constexpr char Motor::COMMAND_RUN_TO_ABS_POS[];
    constexpr char Motor::COMMAND_RUN_TO_REL_POS[];
    constexpr char Motor::COMMAND_STOP[];

    constexpr char Motor::ENCODER_POLARITY_INVERSED[];
    constexpr char Motor::ENCODER_POLARITY_NORMAL[];
    constexpr char Motor::POLARITY_INVERSED[];
    constexpr char Motor::POLARITY_NORMAL[];

    constexpr char Motor::STATE_HOLDING[];
    constexpr char Motor::STATE_OVERLOADED[];
    constexpr char Motor::STATE_RAMPING[];
    constexpr char Motor::STATE_RUNNING[];
    constexpr char Motor::STATE_STALLED[];

    constexpr char Motor::STOP_ACTION_BRAKE[];
    constexpr char Motor::STOP_ACTION_COAST[];
    constexpr char Motor::STOP_ACTION_HOLD[];

    constexpr double Motor::_ANGLE_TO_CM;

    std::vector<std::pair<const char*, const char*>> Motor::speed_sp_table;
    bool Motor::cached = false;
    
    Motor::Motor(const std::string& port, const std::string& driver_name) : Device(port, "/sys/class/tacho-motor/motor", driver_name, _motor_pre_opens)
    {
        _max_speed = 1000;
        _count_per_rot = 360;
        if(!Motor::cached)
        {
            cache_speed_sp_table();
            cached = true;
        }
        _max_rps = static_cast<double>(_max_speed) / static_cast<double>(_count_per_rot);
        _max_rpm = _max_rps * 60;
        _max_dps = _max_rps * 360;
        _max_dpm = _max_rpm * 360;


        _position_fd = open((_directory + "position").c_str(), O_RDWR);
    }
    void Motor::pre_read()
    {
        Device::pre_read();
        _commands = get_pre_read_string("commands");
        _count_per_rot = get_pre_read_int("count_per_rot");
        _count_per_m = get_pre_read_int("count_per_m");
        _full_travel_count = get_pre_read_int("full_travel_count");
        _max_speed = get_pre_read_int("max_speed");
        _stop_actions = get_pre_read_string("stop_actions");
    }
    void Motor::cache_speed_sp_table()
    {
        const char* zero = "0";
        speed_sp_table.emplace_back(zero, zero);
        for (int j = 1; j < 1600; j++)
        {
            char* buff1 = new char[4];
            char* buff2 = new char[5];
            sprintf(buff1, "%d", j);
            sprintf(buff2, "%d", -j);
            speed_sp_table.emplace_back(buff1, buff2);
        }
    }
    Motor &Motor::set_command(const char *command)
    {
        writeString("command", command);
        return *this;
    }

    int Motor::get_duty_cycle() const
    {
        int fd = _fd.find("duty_cycle")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 4));
    }

    int Motor::get_duty_cycle_sp() const
    {
        int fd = _fd.find("duty_cycle_sp")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 4));
    }

    Motor &Motor::set_duty_cycle_sp(const int value)
    {
        if(value >= 0)
        {
            writeString("duty_cycle_sp", speed_sp_table[value].first);
        }
        else
        {
            writeString("duty_cycle_sp", speed_sp_table[-value].second);
        }
        return *this;
    }

    bool Motor::is_holding() const
    {
        return get_state().find(STATE_HOLDING) != std::string::npos;
    }
    bool Motor::is_overloaded() const
    {
        return get_state().find(STATE_OVERLOADED) != std::string::npos;
    }
    bool Motor::is_ramping() const
    {
       return get_state().find(STATE_RAMPING) != std::string::npos;
    }
    bool Motor::is_running() const
    {
        return get_state().find(STATE_RUNNING) != std::string::npos;
    }
    bool Motor::is_stalled() const
    {
        return get_state().find(STATE_STALLED) != std::string::npos;
    }
    std::string Motor::get_state() const
    {
        int fd = _fd.find("state")->second;
        lseek(fd, 0, SEEK_SET);
        return readString(fd, 100);
    }
    std::string Motor::get_polarity() const
    {
        int fd = _fd.find("polarity")->second;
        lseek(fd, 0, SEEK_SET);
        return readString(fd, 15);
    }
    Motor &Motor::set_polarity(const char *value)
    {
        writeString("polarity", value);
        return *this;
    }
    long int Motor::get_position_angle() const
    {
        lseek(_position_fd, 0, SEEK_SET);
        char* end;
        long int value = std::strtol(read_c_string(_position_fd, 8), &end, 10);
        return value;
    }
    Motor &Motor::set_position_angle(const int value)
    {
        if(value >= 0)
        {
            writeString(_position_fd, speed_sp_table[value].first);
        }
        else
        {
            writeString(_position_fd, speed_sp_table[-value].second);
        }        
        return *this;
    }
    double Motor::get_position_cm() const
    {
        return get_position_angle() / _ANGLE_TO_CM;
    }
    Motor &Motor::set_position_cm(const double value)
    {
        return set_position_angle(value * _ANGLE_TO_CM);
    }
    int Motor::get_position_sp() const
    {
        int fd = _fd.find("position_sp")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 8));
    }
    Motor &Motor::set_position_sp(const int value)
    {
        char* buffer = new char[5];
        sprintf(buffer, "%d", value);
        writeString("position_sp", buffer);
        return *this;
    }
    int Motor::get_ramp_down_sp() const
    {
        int fd = _fd.find("ramp_down_sp")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 8));
    }
    Motor &Motor::set_ramp_down_sp(const int value)
    {
        char* buffer = new char[5];
        sprintf(buffer, "%d", value);
        writeString("ramp_down_sp", buffer);
        return *this;
    }
    int Motor::get_ramp_up_sp() const
    {
        int fd = _fd.find("ramp_up_sp")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 8));
    }

    Motor &Motor::set_ramp_up_sp(const int value)
    {
        char* buffer = new char[5];
        sprintf(buffer, "%d", value);
        writeString("ramp_up_sp", buffer);
        return *this;
    }
    int Motor::get_speed() const
    {
        int fd = _fd.find("speed")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 5));
    }
    int Motor::get_speed_sp() const
    {
        int fd = _fd.find("speed_sp")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 5));
    }
    Motor &Motor::set_speed_sp(const int value)
    {
        if(value > 0)
        {
            writeString("speed_sp", speed_sp_table[value].first);
        }
        else
        {
            writeString("speed_sp", speed_sp_table[-value].second);
        }
        return *this;
    }
    std::string Motor::get_stop_action() const
    {
        int fd = _fd.find("stop_action")->second;
        lseek(fd, 0, SEEK_SET);
        return readString(fd, 15);
    }
    Motor &Motor::set_stop_action(const char *value)
    {
        writeString("stop_action", value);
        return *this;
    }
    int Motor::get_time_sp() const
    {
        int fd = _fd.find("time_sp")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 5));
    }
    Motor &Motor::set_time_sp(const int value)
    {
        char* buffer = new char[5];
        sprintf(buffer, "%d", value);
        writeString("time_sp", buffer);
        return *this;
    }
    Motor& Motor::reset()
    {
        set_command(COMMAND_RESET);
        return *this;
    }
    Motor &Motor::run_direct()
    {
        set_command(COMMAND_RUN_DIRECT);
        return *this;
    }
    Motor &Motor::run_forever()
    {
        set_command(COMMAND_RUN_FOREVER);
        return *this;
    }
    Motor &Motor::run_timed(const int speed_sp, const int time_sp, const char *stop_action)
    {
        set_speed_sp(speed_sp);
        set_time_sp(time_sp);
        set_stop_action(stop_action);
        set_command(COMMAND_RUN_TIMED);
        return *this;
    }
    Motor &Motor::run_to_abs_pos(const int speed_sp, const int position_sp, const char *stop_action)
    {
        set_speed_sp(speed_sp);
        set_position_sp(position_sp);
        set_stop_action(stop_action);
        set_command(COMMAND_RUN_TO_ABS_POS);
        return *this;
    }
    Motor &Motor::run_to_rel_pos(const int speed_sp, const int position_sp, const char *stop_action)
    {
       set_speed_sp(speed_sp);
       set_position_sp(position_sp);
       set_stop_action(stop_action);
       set_command(COMMAND_RUN_TO_REL_POS);
       return *this;
    }
    Motor &Motor::stop(const char *stop_action)
    {
        // maybe remove param and this if for better performance?
        if(stop_action != "")
        {
            set_stop_action(stop_action);
        }
        set_command(COMMAND_STOP);
        return *this;
    }

#pragma endregion
#pragma region MediumMotor
MediumMotor::MediumMotor(const std::string &port):Motor(port, "lego-ev3-m-motor"){}
#pragma endregion
#pragma region Led

    // {"max_brightness", O_RDONLY},
    // {"brightness", O_RDWR},
    // {"trigger", O_RDWR},
    // {"delay_on", O_RDWR},
    // {"delay_off", O_RDWR},

    Led::Led(const std::string& name) : Device(name, "/sys/class/leds/", "lego-ev3-led", _led_pre_opens, std::map<std::string, std::set<std::string>>()){} // driver_name is probably wrong

    int Led::get_max_brightness() const
    {
        int fd = _fd.find("max_brightness")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 4));
    }

    int Led::get_brightness() const
    {
        int fd = _fd.find("brightness")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 4));
    }
    Led &Led::set_brightness(const int value)
    {
        char* buffer = new char[5];
        sprintf(buffer, "%d", value);
        writeString("brightness", buffer);
        return *this;
    }
    std::string Led::get_triggers() const
    {
        int fd = _fd.find("trigger")->second;
        lseek(fd, 0, SEEK_SET);
        return rstrip(readString(fd, 100));
    }
    std::string Led::get_trigger() const
    {
        int fd = _fd.find("trigger")->second;
        lseek(fd, 0, SEEK_SET);
        return readString(fd, 10);
    }
    Led &Led::set_trigger(const char* value)
    {
        writeString("trigger", value);
        return *this;
    }
    // int Led::get_delay_on() const
    // {
    //     int fd = _fd.find("delay_on")->second;
    //     lseek(fd, 0, SEEK_SET);
    //     return std::stoi(readString(fd, 40));
    // }
    // Led &Led::set_delay_on(const int value)
    // {
    //     char* buffer = new char[5];
    //     sprintf(buffer, "%d", value);
    //     writeString("delay_on", buffer);
    //     return *this;
    // }
    // int Led::get_delay_off() const
    // {
    //     int fd = _fd.find("delay_off")->second;
    //     lseek(fd, 0, SEEK_SET);
    //     return std::stoi(readString(fd, 40));
    // }
    // Led &Led::set_delay_off(const int value)
    // {
    //     char* buffer = new char[5];
    //     sprintf(buffer, "%d", value);
    //     writeString("delay_off", buffer);
    //     return *this;
    // }
    double Led::get_brightness_pct() const
    {
        return static_cast<double>(get_brightness()) / get_max_brightness();
    }
    Led &Led::set_brightness_pct(double value)
    {
        return set_brightness(value * get_max_brightness());
    }
    void Led::on()
    {
        set_brightness(get_max_brightness()); 
    }
    void Led::off()
    {
        set_brightness(0);
    }
    void Led::all_off()
    {
        red_left.off();
        red_right.off();
        green_left.off();
        green_right.off();
    }
    void Led::set_all(const int red, const int green)
    {
        red_left.set_brightness(red);
        red_right.set_brightness(red);
        green_left.set_brightness(green);
        green_right.set_brightness(green);
    }
    Led Led::red_left{"led0:red:brick-status"};
    Led Led::red_right{"led1:red:brick-status"};
    Led Led::green_left{"led0:green:brick-status"};
    Led Led::green_right{"led1:green:brick-status"};

#pragma endregion
#pragma region PowerSupply

    PowerSupply::PowerSupply() : Device("/sys/class/power_supply/lego-ev3-battery/", "lego-ev3-battery" , _power_supply_pre_opens){}

    // in microamps
    int PowerSupply::get_measured_current() const
    {
        int fd = _fd.find("current_now")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 10));
    }
    // in microvolts
    int PowerSupply::get_measured_voltage() const
    {
        int fd = _fd.find("voltage_now")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 10));
    }
    int PowerSupply::get_max_voltage() const
    {
        int fd = _fd.find("voltage_max_design")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 10));
    }
    int PowerSupply::get_min_voltage() const
    {
        int fd = _fd.find("voltage_min_design")->second;
        lseek(fd, 0, SEEK_SET);
        return std::stoi(readString(fd, 10));
    }
    std::string PowerSupply::get_technology() const
    {
        int fd = _fd.find("technology")->second;
        lseek(fd, 0, SEEK_SET);
        return readString(fd, 10);
    }
    std::string PowerSupply::get_type() const
    {
        int fd = _fd.find("type")->second;
        lseek(fd, 0, SEEK_SET);
        return readString(fd, 10);
    }
    double PowerSupply::get_measured_amps() const
    {
        return static_cast<double>(get_measured_current()) / 1000000.0;
    }
    double PowerSupply::get_measured_volts() const
    {
        return static_cast<double>(get_measured_voltage()) / 1000000.0;
    }

    PowerSupply PowerSupply::battery;


#pragma endregion
#pragma region Button

    Button::file_descriptor::file_descriptor(const char *path, int flags)
        : _fd(open(path, flags)){}
    Button::file_descriptor::~file_descriptor() 
    {
        if (_fd != -1) close(_fd);
    }
    Button::Button(int bit)
        : _bit(bit),
        _buf((KEY_CNT + bits_per_long - 1) / bits_per_long),
        _fd( new file_descriptor("/dev/input/by-path/platform-gpio_keys-event", O_RDONLY) ){ }

    bool Button::pressed() const 
    {
    #ifndef NO_LINUX_HEADERS
        if (ioctl(*_fd, EVIOCGKEY(_buf.size()), _buf.data()) < 0) 
        {
            // handle error
        }
    #endif
        return (_buf[_bit / bits_per_long] & 1 << (_bit % bits_per_long));
    }

    bool Button::process() 
    {
        bool new_state = pressed();

        if (new_state != _state) 
        {
            _state = new_state;
            if (onclick) onclick(new_state);
            return true;
        }

        return false;
    }

    #ifndef NO_LINUX_HEADERS
    Button Button::back (KEY_BACKSPACE);
    Button Button::left (KEY_LEFT);
    Button Button::right(KEY_RIGHT);
    Button Button::up   (KEY_UP);
    Button Button::down (KEY_DOWN);
    Button Button::enter(KEY_ENTER);
    #endif

    bool Button::process_all() {
        std::array<bool, 6> changed{{
            back. process(),
                left. process(),
                right.process(),
                up.   process(),
                down. process(),
                enter.process()
        }};
        return std::any_of(changed.begin(), changed.end(), [](bool c){ return c; });
    }
#pragma endregion
#pragma region Sound
    void Sound::beep(const std::string &args, bool bSynchronous) 
    {
        std::ostringstream cmd;
        cmd << "/usr/bin/beep " << args;
        if (!bSynchronous) cmd << " &";
        std::system(cmd.str().c_str());
    }
    void Sound::tone(
            const std::vector< std::vector<float> > &sequence,
            bool bSynchronous
            )
    {
        std::ostringstream args;
        bool first = true;

        for(auto v : sequence) {
            if (first) 
            {
                first = false;
            } else 
            {
                args << " -n";
            }

            if (v.size() > 0) 
            {
                args << " -f " << v[0];
            } else {
                continue;
            }

            if (v.size() > 1) 
            {
                args << " -l " << v[1];
            } else {
                continue;
            }

            if (v.size() > 2) 
            {
                args << " -D " << v[2];
            } else {
                continue;
            }
        }

        beep(args.str(), bSynchronous);
    }

    void Sound::tone(float frequency, float ms, bool bSynchronous) 
    {
        tone({{frequency, ms, 0.0f}}, bSynchronous);
    }

    void Sound::play(const std::string &soundfile, bool bSynchronous) 
    {
        std::ostringstream cmd;
        cmd << "/usr/bin/aplay -q " << soundfile;

        if (!bSynchronous) cmd << " &";

        std::system(cmd.str().c_str());
    }

    void Sound::speak(const std::string &text, bool bSynchronous) 
    {
        std::ostringstream cmd;

        cmd << "/usr/bin/espeak -a 200 --stdout \"" << text << "\""
            << " | /usr/bin/aplay -q";

        if (!bSynchronous) cmd << " &";

        std::system(cmd.str().c_str());
    }
#pragma endregion
#pragma region Lcd
    Lcd::Lcd() :
        _fb(nullptr), _fbsize(0), _llength(0), _xres(0), _yres(0), _bpp(0)
    {
        init();
    }

    //-----------------------------------------------------------------------------
    Lcd::~Lcd() 
    {
        deinit();
    }

    //-----------------------------------------------------------------------------
    void Lcd::fill(unsigned char pixel) 
    {
        if (_fb && _fbsize) 
        {
            memset(_fb, pixel, _fbsize);
        }
    }

    //-----------------------------------------------------------------------------
    void Lcd::init() 
    {
        using namespace std;

    #ifdef _LINUX_FB_H
        int fbf = open("/dev/fb0", O_RDWR);
        if (fbf < 0)
            return;

        fb_fix_screeninfo i;
        if (ioctl(fbf, FBIOGET_FSCREENINFO, &i) < 0)
            return;

        _fbsize  = i.smem_len;
        _llength = i.line_length;

        _fb = (unsigned char*)mmap(NULL, _fbsize, PROT_READ|PROT_WRITE, MAP_SHARED, fbf, 0);
        if (_fb == nullptr)
            return;

        fb_var_screeninfo v;

        if (ioctl(fbf, FBIOGET_VSCREENINFO, &v) < 0)
            return;

        _xres = v.xres;
        _yres = v.yres;
        _bpp  = v.bits_per_pixel;
    #endif
    }
    void Lcd::deinit() 
    {
        if (_fb) 
        {
            munmap(_fb, 0);
        }

        _fbsize = 0;
    }
#pragma endregion
#pragma region Stopwatch
    Stopwatch::Stopwatch() : running(false), elapsed(std::chrono::duration<double>::zero()) {}

    void Stopwatch::start() {
        if (!running) {
            running = true;
            startTime = std::chrono::steady_clock::now();
        }
    }
    void Stopwatch::stop() {
        if (running) {
            elapsed += std::chrono::steady_clock::now() - startTime;
            running = false;
        }
    }
    void Stopwatch::reset() {
        running = false;
        elapsed = std::chrono::duration<double>::zero();
    }
    double Stopwatch::elapsedSeconds() const {
        if (running) {
            return elapsed.count() + std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count();
        } else {
            return elapsed.count();
        }
    }
#pragma endregion

}
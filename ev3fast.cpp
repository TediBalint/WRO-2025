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
#pragma endregion
#pragma region Device

    Device::Device(const std::string& port, const std::string& dir_base, const std::string& driver_name)
    : _DIRECTORY_BASE(dir_base),  
      _DRIVER_NAME(driver_name)
    {
        connect(port);
        pre_read();
    }
    Device::Device(const std::string& name, const std::string& dir_base, const std::string& driver_name, const std::map<std::string, std::set<std::string>> &match)
        : 
        _DIRECTORY_BASE(dir_base),  
      _DRIVER_NAME(driver_name)
    {
        connect(_DIRECTORY_BASE, name, match);
    }
    Device::Device(const std::string &directory, const std::string &driver_name) : 
    _directory(directory),
    _DRIVER_NAME(driver_name)
    {}
    Device::~Device()
    {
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
    int Device::open_fd(const std::string &name, const int flag)
    {
        return open((_directory + name).c_str(), flag);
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
    Sensor::Sensor(const std::string &port, const std::string &driver_name) : Device(port, "/sys/class/lego-sensor/sensor", driver_name)
    {
        _currentMode = get_file_content(_directory + "mode");
        _fd_bin_data = open_fd("bin_data", O_RDONLY);
        _fd_bin_data_format = open_fd("bin_data_format", O_RDONLY);
        _fd_command = open_fd("command", O_WRONLY);
        _fd_decimals = open_fd("decimals", O_RDONLY);
        _fd_mode = open_fd("mode", O_RDWR);
        _fd_num_values = open_fd("num_values", O_RDONLY);
        _fd_units = open_fd("units", O_RDONLY);
    }
    Sensor::~Sensor()
    {
        close(_fd_bin_data);
        close(_fd_bin_data_format);
        close(_fd_command);
        close(_fd_decimals);
        close(_fd_mode);
        close(_fd_num_values);
        close(_fd_units);
    }

    std::vector<char> Sensor::get_bin_data(const std::string& format)
    {
        int value_size = Sensor::_BYTES_FMT.find(get_bin_data_format())->second.first;
        int num_bytes = get_num_values() * value_size;
        std::vector<char> buffer(num_bytes);
        read(_fd_bin_data, buffer.data(), num_bytes);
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
            lseek(_fd_bin_data_format, 0, SEEK_SET);
            _bin_data_format = rstrip(readString(_fd_bin_data_format, 20));
            _bin_data_format_mode = _currentMode;
        }
        return _bin_data_format;
    }
    Sensor& Sensor::set_command(const char* command)
    {
        writeString(_fd_command, command);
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
            lseek(_fd_decimals, 0, SEEK_SET);
            _decimals = std::stoi(readString(_fd_decimals, 10));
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
            writeString(_fd_mode, mode);
            _currentMode = mode;
        }
        return *this;
    }
    int Sensor::get_num_values()
    {
        if(_num_values_mode != _currentMode)
        {
            lseek(_fd_num_values, 0, SEEK_SET);
            _num_values = std::stoi(rstrip(readString(_fd_num_values, 10)));
            _num_values_mode = _currentMode;
        }
        return _num_values;
    }
    std::string Sensor::get_units()
    {
        if(_units_mode != _currentMode)
        {
            lseek(_fd_units, 0, SEEK_SET);
            _units = rstrip(readString(_fd_units, 10));
            _units_mode = _currentMode;
        }
        return _units;
    }
    std::string Sensor::get_value(int n)
    {
        int value_size = _BYTES_FMT.find(get_bin_data_format())->second.first;
        int startByte = n * value_size;
        lseek(_fd_bin_data, startByte, SEEK_SET);
        int endByte = startByte + value_size;
        // Assume binary format is same as size of values
        return readString(_fd_bin_data, endByte - startByte);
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
        lseek(_fd_bin_data, 0, SEEK_SET);
        int16_t value;
        read(_fd_bin_data, &value, sizeof(value));
        return value;
    }

    // IMPORTANT to ensure before that mode is MODE_GYRO_RATE
    int16_t GyroSensor::get_rate() const 
    {
        lseek(_fd_bin_data, 0, SEEK_SET);
        int16_t value;
        read(_fd_bin_data, &value, sizeof(value));
        return value;
    }

    // IMPORTANT to ensure before that mode is MODE_GYRO_G_A
    std::pair<int16_t, int16_t> GyroSensor::get_angle_and_rate() const 
    {
        lseek(_fd_bin_data, 0, SEEK_SET);
        uint8_t buffer[4];
        std::pair<int16_t, int16_t> outPut;
        read(_fd_bin_data, buffer, sizeof(buffer));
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
        
        lseek(_fd_bin_data, 0, SEEK_SET);
        int8_t data;
        read(_fd_bin_data, &data, sizeof(data));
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
        lseek(_fd_bin_data, 0, SEEK_SET);
        uint8_t buffer[6];
        read(_fd_bin_data, &buffer, sizeof(buffer));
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
        lseek(_fd_bin_data, 0, SEEK_SET);
        read(_fd_bin_data, &red, sizeof(red));
        return red;
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t ColorSensor::get_green() const
    {
        int16_t green;
        lseek(_fd_bin_data, 2, SEEK_SET);
        read(_fd_bin_data, &green, sizeof(green));
        return green;
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t ColorSensor::get_blue() const
    {
        int16_t blue;
        lseek(_fd_bin_data, 4, SEEK_SET);
        read(_fd_bin_data, &blue, sizeof(blue));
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
    
    Motor::Motor(const std::string& port, const std::string& driver_name) : Device(port, "/sys/class/tacho-motor/motor", driver_name)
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

        _fd_command = open_fd("command", O_WRONLY);
        _fd_duty_cycle = open_fd("duty_cycle", O_RDONLY);
        _fd_duty_cycle_sp = open_fd("duty_cycle_sp", O_RDWR);
        _fd_polarity = open_fd("polarity", O_RDWR);
        _fd_position = open_fd("position", O_RDWR);
        _fd_position_sp = open_fd("position_sp", O_RDWR);
        _fd_ramp_down_sp = open_fd("ramp_down_sp", O_RDWR);
        _fd_ramp_up_sp = open_fd("ramp_up_sp", O_RDWR);
        _fd_speed = open_fd("speed", O_RDONLY);
        _fd_speed_sp = open_fd("speed_sp", O_RDWR);
        _fd_state = open_fd("state", O_RDONLY);
        _fd_stop_action = open_fd("stop_action", O_RDWR);
        _fd_time_sp = open_fd("time_sp", O_RDWR);
    }
    Motor::~Motor()
    {
        close(_fd_command);
        close(_fd_duty_cycle);
        close(_fd_duty_cycle_sp);
        close(_fd_polarity);
        close(_fd_position_sp);
        close(_fd_ramp_down_sp);
        close(_fd_ramp_up_sp);
        close(_fd_speed);
        close(_fd_speed_sp);
        close(_fd_state);
        close(_fd_stop_action);
        close(_fd_time_sp);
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
    {        writeString(_fd_command, command);
        return *this;
    }

    int Motor::get_duty_cycle() const
    {
        lseek(_fd_duty_cycle, 0, SEEK_SET);
        return std::stoi(readString(_fd_duty_cycle, 4));
    }

    int Motor::get_duty_cycle_sp() const
    {
        lseek(_fd_duty_cycle_sp, 0, SEEK_SET);
        return std::stoi(readString(_fd_duty_cycle_sp, 4));
    }

    Motor &Motor::set_duty_cycle_sp(const int value)
    {
        if(value >= 0)
        {
            writeString(_fd_duty_cycle_sp, speed_sp_table[value].first);
        }
        else
        {
            writeString(_fd_duty_cycle_sp, speed_sp_table[-value].second);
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
        lseek(_fd_state, 0, SEEK_SET);
        return readString(_fd_state, 15);
    }
    std::string Motor::get_polarity() const
    {
        lseek(_fd_polarity, 0, SEEK_SET);
        return readString(_fd_polarity, 15);
    }
    Motor &Motor::set_polarity(const char *value)
    {
        writeString(_fd_polarity, value);
        return *this;
    }
    long int Motor::get_position_angle() const
    {
        lseek(_fd_position, 0, SEEK_SET);
        char* end;
        long int value = std::strtol(read_c_string(_fd_position, 8), &end, 10);
        return value;
    }
    Motor &Motor::set_position_angle(const int value)
    {
        if(value >= 0)
        {
            writeString(_fd_position, speed_sp_table[value].first);
        }
        else
        {
            writeString(_fd_position, speed_sp_table[-value].second);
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
        lseek(_fd_position_sp, 0, SEEK_SET);
        return std::stoi(readString(_fd_position_sp, 8));
    }
    Motor &Motor::set_position_sp(const int value)
    {
        char* buffer = new char[5];
        sprintf(buffer, "%d", value);
        writeString(_fd_position_sp, buffer);
        return *this;
    }
    int Motor::get_ramp_down_sp() const
    {
        lseek(_fd_ramp_down_sp, 0, SEEK_SET);
        return std::stoi(readString(_fd_ramp_down_sp, 5));
    }
    Motor &Motor::set_ramp_down_sp(const int value)
    {
        char* buffer = new char[5];
        sprintf(buffer, "%d", value);
        writeString(_fd_ramp_down_sp, buffer);
        return *this;
    }
    int Motor::get_ramp_up_sp() const
    {
        lseek(_fd_ramp_up_sp, 0, SEEK_SET);
        return std::stoi(readString(_fd_ramp_up_sp, 5));
    }
    Motor &Motor::set_ramp_up_sp(const int value)
    {
        char* buffer = new char[5];
        sprintf(buffer, "%d", value);
        writeString(_fd_ramp_up_sp, buffer);
        return *this;
    }
    int Motor::get_speed() const
    {
        lseek(_fd_speed, 0, SEEK_SET);
        return std::stoi(readString(_fd_speed, 5));
    }
    int Motor::get_speed_sp() const
    {
        lseek(_fd_speed_sp, 0, SEEK_SET);
        return std::stoi(readString(_fd_speed_sp, 5));
    }
    Motor &Motor::set_speed_sp(const int value)
    {
        if(value > 0)
        {
            writeString(_fd_speed_sp, speed_sp_table[value].first);
        }
        else
        {
            writeString(_fd_speed_sp, speed_sp_table[-value].second);
        }
        return *this;
    }
    std::string Motor::get_stop_action() const
    {
        lseek(_fd_stop_action, 0, SEEK_SET);
        return readString(_fd_stop_action, 15);
    }
    Motor &Motor::set_stop_action(const char *value)
    {
        writeString(_fd_stop_action, value);
        return *this;
    }
    int Motor::get_time_sp() const
    {
        lseek(_fd_time_sp, 0, SEEK_SET);
        return std::stoi(readString(_fd_time_sp, 5));
    }
    Motor &Motor::set_time_sp(const int value)
    {
        char* buffer = new char[5];
        sprintf(buffer, "%d", value);
        writeString(_fd_time_sp, buffer);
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

    Led::Led(const std::string& name) : Device(name, "/sys/class/leds/", "lego-ev3-led", std::map<std::string, std::set<std::string>>())
    {
        _fd_max_brightness = open_fd("max_brightness", O_RDONLY);
        _fd_brightness = open_fd("brightness", O_RDWR);
        _fd_trigger = open_fd("trigger", O_RDWR);
        // _fd_delay_on = open_fd("delay_on", O_RDWR);
        // _fd_delay_off = open_fd("delay_off", O_RDWR); doesnt work for some reason 
    } // driver_name is probably wrong
    Led::~Led()
    {
        close(_fd_max_brightness);
        close(_fd_brightness);
        close(_fd_trigger);
    }
    int Led::get_max_brightness() const
    {
        lseek(_fd_max_brightness, 0, SEEK_SET);
        return std::stoi(readString(_fd_max_brightness, 4));
    }
    int Led::get_brightness() const
    {
        lseek(_fd_brightness, 0, SEEK_SET);
        return std::stoi(readString(_fd_brightness, 4));
    }
    Led &Led::set_brightness(const int value)
    {
        char* buffer = new char[5];
        sprintf(buffer, "%d", value);
        writeString(_fd_brightness, buffer);
        return *this;
    }
    std::string Led::get_triggers() const
    {
        lseek(_fd_trigger, 0, SEEK_SET);
        return rstrip(readString(_fd_trigger, 100));
    }
    std::string Led::get_trigger() const
    {
        lseek(_fd_trigger, 0, SEEK_SET);
        return readString(_fd_trigger, 10);
    }
    Led &Led::set_trigger(const char* value)
    {
        writeString(_fd_trigger, value);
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
    
    PowerSupply::PowerSupply() : Device("/sys/class/power_supply/lego-ev3-battery/", "lego-ev3-battery") 
    {
        _fd_current_now = open_fd("current_now", O_RDONLY);
        _fd_voltage_now = open_fd("voltage_now", O_RDONLY);
        _fd_voltage_max_design = open_fd("voltage_max_design", O_RDONLY);
        _fd_voltage_min_design = open_fd("voltage_min_design", O_RDONLY);
        _fd_technology = open_fd("technology", O_RDONLY);
        _fd_type = open_fd("type", O_RDONLY);
    }
    PowerSupply::~PowerSupply()
    {
        close(_fd_current_now);
        close(_fd_voltage_now);
        close(_fd_voltage_max_design);
        close(_fd_voltage_min_design);
        close(_fd_technology);
        close(_fd_type);
    }
    // in microamps
    int PowerSupply::get_measured_current() const
    {
        lseek(_fd_current_now, 0, SEEK_SET);
        return std::stoi(readString(_fd_current_now, 10));
    }
    // in microvolts
    int PowerSupply::get_measured_voltage() const
    {
        lseek(_fd_voltage_now, 0, SEEK_SET);
        return std::stoi(readString(_fd_voltage_now, 10));
    }
    int PowerSupply::get_max_voltage() const
    {
        lseek(_fd_voltage_max_design, 0, SEEK_SET);
        return std::stoi(readString(_fd_voltage_max_design, 10));
    }
    int PowerSupply::get_min_voltage() const
    {
        lseek(_fd_voltage_min_design, 0, SEEK_SET);
        return std::stoi(readString(_fd_voltage_min_design, 10));
    }
    std::string PowerSupply::get_technology() const
    {
        lseek(_fd_technology, 0, SEEK_SET);
        return readString(_fd_technology, 10);
    }
    std::string PowerSupply::get_type() const
    {
        lseek(_fd_type, 0, SEEK_SET);
        return readString(_fd_type, 10);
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
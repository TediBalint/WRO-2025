#include "ev3fast.h"

#include <sstream>
#include <iostream>
#include <fstream>
#include <utility>
#include <dirent.h>
#include <poll.h>
#include <cmath>
#include <cctype>
#include <string>
#include <cstdio>
#include <regex>
#include <numeric>

#include <sys/mman.h>
#include <fcntl.h>

#include "large_font.xbm"
#include "normal_font.xbm"
#include "small_font.xbm"


#ifndef NO_LINUX_HEADERS
#  include <linux/fb.h>
#  include <linux/input.h>
#endif

// arm-linux-gnueabi-g++ -Wno-psabi -o main GyroSensorTest.cpp ev3fast.cpp robot.cpp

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
    std::vector<std::string> split(const std::string &s, char delimiter) 
    {
        std::vector<std::string> tokens;
        std::string token;
        std::istringstream tokenStream(s);
        while (std::getline(tokenStream, token, delimiter)) {
            tokens.push_back(token);
        }
        return tokens;
    }
    std::string join(const std::vector<int>& vec, const std::string& delimiter) 
    {
        std::ostringstream oss;
        for (size_t i = 0; i < vec.size(); ++i) {
            oss << vec[i];
            if (i != vec.size() - 1) { // Add delimiter except after the last element
                oss << delimiter;
            }
        }
        return oss.str();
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
    void print_memory_info()
    {
        fprintf(stderr, "%s\n%s\n", get_memory_usage().c_str(), get_total_memory().c_str());
    }
    std::string get_cpu_info()
    {
        std::ifstream cpuInfoFile("/proc/cpuinfo");
        std::stringstream cpuInfoStream;
        cpuInfoStream << cpuInfoFile.rdbuf(); 
        return cpuInfoStream.str();
    }
    int fast_atoi( const char * str )
    {
        
        int sign = 1;
        if (*str == '-')
        {
            sign = -1;
            *str++;
        }

        int val = 0;
        while( *str ) {
            if(*str == '\n') 
            {
                return val * sign;
            }
            val = val*10 + (*str++ - '0');
        }
        return val * sign;
    }

    // bool is_numeric(const std::string &str)
    // {
    //     return !str.empty() && std::all_of(str.begin(), str.end(), ::isdigit);
    // }
    bool is_numeric(const std::string &str)
    {
        if (str.empty())
            return false;

        try
        {
            std::size_t pos;
            double value = std::stod(str, &pos);  // Convert string to double
            return pos == str.size() && (!std::isnan(value));  // Check if the entire string was used
        }
        catch (const std::invalid_argument&) 
        {
            return false;  // Conversion failed
        }
        catch (const std::out_of_range&) 
        {
            return false;  // Number out of range
        }
    }

#pragma endregion
#pragma region Constants
    static const int bits_per_long = sizeof(long) * 8;
#pragma endregion
#pragma region Cache

    const std::string Cache::CACHE_DIR_BASE = "Cache_Values";
    const std::string Cache::ANLGE_SPEED_DIFF_FILE_NAME = "angle_speed_diff_table.txt";

    std::vector<std::pair<const char*, const char*>> Cache::int_to_char_table; // around 39 kb
    std::vector<std::vector<double>> Cache::angle_speed_diff_table(9, std::vector<double>(241, 0.0)); // around 150 kb

    void Cache::make_int_char_cache_table(const int size)
    {
        const char* zero = "0";
        int_to_char_table.emplace_back(zero, zero);
        for (int j = 1; j < size; j++)
        {
            char* buff1 = new char[4];
            char* buff2 = new char[5];
            sprintf(buff1, "%d", j);
            sprintf(buff2, "%d", -j);
            int_to_char_table.emplace_back(buff1, buff2);
        }
    }
    bool Cache::is_valid_line(std::string &line)
    {
        return std::isdigit(line[0]) && line[1] == '.';
    }
    // bit slow
    void Cache::make_angle_speed_diff_table()
    {
        // 8.16 battery its good
        fprintf(stderr, "started making angle_speed_diff_table\n");
        std::ifstream file(CACHE_DIR_BASE + "/" + ANLGE_SPEED_DIFF_FILE_NAME);

        if (!file.is_open()) 
        {
            fprintf(stderr, "Error opening file: %s\n", ANLGE_SPEED_DIFF_FILE_NAME.c_str());
            return;
        }

        int i = 0;
        std::string line;
        while (std::getline(file, line)) 
        {
            if(i >= angle_speed_diff_table[0].size())
            {
                i = 0;
            }
            if(is_valid_line(line))
            {
                double gyro_angle_diff = std::stod(split(line, ';')[0]);
                double measured_volts = std::stod(split(line, ';')[1]);
                int fist_index = get_index_from_volts(measured_volts);
                if(angle_speed_diff_table[fist_index][i] != 0)
                {
                    angle_speed_diff_table[fist_index][i] = (angle_speed_diff_table[fist_index][i] + gyro_angle_diff) / 2;
                }
                else
                {
                    angle_speed_diff_table[fist_index][i] = gyro_angle_diff;
                }
            }
            i++;
        }


        file.close();
        ensure_angle_speed_diff_table();
        fprintf(stderr, "finished making angle_speed_diff_table\n");

        fprintf(stderr, "started smoothening\n");
        math::MatrixSmoothener<math::LinearSmoothener> smoothener(angle_speed_diff_table, 0);
        fprintf(stderr, "finished smoothening\n");
    }
    void Cache::ensure_angle_speed_diff_table()
    {
        for (int i = 0; i < angle_speed_diff_table.size(); i++)
        {
            const double sum = std::accumulate(angle_speed_diff_table[i].begin(), angle_speed_diff_table[i].end(), 0.0);
            if (sum == 0)
            {
                set_closest_not_null_speed_diff(i);
            }
            
        }
        
    }
    void Cache::set_closest_not_null_speed_diff(const int index)
    {
        int left = index; 
        int right = index;

        double left_sum = 0;
        double right_sum = 0;

        for (; left >= 0; left--)
        {
            left_sum = std::accumulate(angle_speed_diff_table[left].begin(), angle_speed_diff_table[left].end(), 0.0);
            if(left_sum != 0)
            {
                break;
            }
        }
        for (; right < angle_speed_diff_table.size(); right++)
        {
            right_sum = std::accumulate(angle_speed_diff_table[right].begin(), angle_speed_diff_table[right].end(), 0.0);
            if(right_sum != 0)
            {
                break;
            }
        }
        if(left_sum != 0 && right_sum != 0)
        {
            for (int j = 0; j < angle_speed_diff_table[left].size(); j++)
            {
                angle_speed_diff_table[index][j] = (angle_speed_diff_table[left][j] + angle_speed_diff_table[right][j]) / 2;
            }
        }
        else if(left_sum != 0)
        {
            angle_speed_diff_table[index] = angle_speed_diff_table[left];
            
        }    
        else if(right_sum != 0)
        {
            angle_speed_diff_table[index] = angle_speed_diff_table[right];
        }
        else
        {
            fprintf(stderr, "Every value in angle_speed_diff_table is 0\n");
        }
        
    }
#pragma endregion
#pragma region Device

    Device::Device(const std::string& port, const std::string& dir_base, const std::string& driver_name)
    : _DIRECTORY_BASE(dir_base),  
      _DRIVER_NAME(driver_name)
    {
        connect(port);
        if (_is_openable)
        {
            pre_read();
        }
        
        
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
                fprintf(stderr, "WARNING: Port not set for a sensor\n");
                _is_openable = false;
                break;
                // throw std::runtime_error("Port not set for a sensor");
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
    
   
    std::string Device::readString(int fd, size_t size, int startByte) const
    {
        char* buffer = new char[size + 1];
        ssize_t bytesRead = pread(fd, buffer, size, startByte);
        if (bytesRead < 0) {
            delete[] buffer;
            return "1000000"; // could check error instead but this is quicker
        }
        buffer[bytesRead] = '\0';  // Null-terminate the string
        std::string result(buffer);
        delete[] buffer;
        return result;
    }
    char* Device::read_c_string(int fd, size_t size, int startByte) const
    {
        char* buffer = new char[size];
        pread(fd, buffer, size, startByte);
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
        if(_is_openable)
        {
            _port = port;
            _currentMode = get_file_content(_directory + "mode");
            _fd_bin_data = open_fd("bin_data", O_RDONLY);
            _fd_bin_data_format = open_fd("bin_data_format", O_RDONLY);
            _fd_command = open_fd("command", O_WRONLY);
            _fd_decimals = open_fd("decimals", O_RDONLY);
            _fd_mode = open_fd("mode", O_RDWR);
            _fd_num_values = open_fd("num_values", O_RDONLY);
            _fd_units = open_fd("units", O_RDONLY);
        }       
    }
    Sensor::~Sensor()
    {
        if(_is_openable)
        {
            close(_fd_bin_data);
            close(_fd_bin_data_format);
            close(_fd_command);
            close(_fd_decimals);
            close(_fd_mode);
            close(_fd_num_values);
            close(_fd_units);
        }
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
            _bin_data_format = rstrip(readString(_fd_bin_data_format, 20));
            _bin_data_format_mode = _currentMode;
        }
        return _bin_data_format;
    }
    Sensor& Sensor::set_command(const char* command)
    {
        write_c_string(_fd_command, command);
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
            _decimals = fast_atoi(read_c_string(_fd_decimals, 10));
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
            write_c_string(_fd_mode, mode);
            _currentMode = mode;
        }
        return *this;
    }
    int Sensor::get_num_values()
    {
        if(_num_values_mode != _currentMode)
        {
            _num_values = fast_atoi(read_c_string(_fd_num_values, 10));
            _num_values_mode = _currentMode;
        }
        return _num_values;
    }
    std::string Sensor::get_units()
    {
        if(_units_mode != _currentMode)
        {
            _units = rstrip(readString(_fd_units, 10));
            _units_mode = _currentMode;
        }
        return _units;
    }
    std::string Sensor::get_value(int n)
    {
        int value_size = _BYTES_FMT.find(get_bin_data_format())->second.first;
        int startByte = n * value_size;
        int endByte = startByte + value_size;
        // Assume binary format is same as size of values
        return readString(_fd_bin_data, endByte - startByte, startByte);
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
    int16_t GyroSensor::get_angle_raw() const 
    {
        int16_t value;
        pread(_fd_bin_data, &value, sizeof(value), 0);
        return value;
    }

    // IMPORTANT to ensure before that mode is MODE_GYRO_RATE
    int16_t GyroSensor::get_rate() const 
    {
        int16_t value;
        pread(_fd_bin_data, &value, sizeof(value), 0);
        return value;
    }

    // IMPORTANT to ensure before that mode is MODE_GYRO_G_A
    std::pair<int16_t, int16_t> GyroSensor::get_angle_and_rate() const 
    {
        uint8_t buffer[4];
        std::pair<int16_t, int16_t> outPut;
        pread(_fd_bin_data, buffer, sizeof(buffer), 0);
        std::memcpy(&outPut.first, buffer, sizeof(outPut.first));
        std::memcpy(&outPut.second, buffer + sizeof(outPut.first), sizeof(outPut.second));
        return outPut;
    }
    int16_t GyroSensor::get_fast_rate() const
    {
        int16_t value;
        pread(_fd_bin_data, &value, sizeof(value), 0);
        return value;
    }
    // Calibrates for angle mode
    void GyroSensor::calibrate_angle()
    {
        // ensure_mode(MODE_GYRO_CAL);
        // sleep(1);
        ensure_mode(MODE_GYRO_RATE);
        ensure_mode(MODE_GYRO_ANG);
        sleep(0.5);
    }
#pragma endregion
#pragma region Interval
    Interval::Interval(const int start, const int end) 
    : _start(std::min(start, end)), _end(std::max(start, end))
    {
    }
#pragma region Color
    Color::Color(const Interval red, const Interval green, const Interval blue)
    : _red(red), _green(green), _blue(blue)
    {
    }
    Color::Color(const int red, const int green, const int blue, const int offset)
    : _red(red - offset, red + offset), _green(green - offset, green + offset), _blue(blue - offset, blue + offset)
    {
    }
    Color::Color(const int red_start, const int red_end, const int green_start, const int green_end, const int blue_start, const int blue_end)
    : _red(red_start, red_end), _green(green_start, green_end), _blue(blue_start, blue_end)
    {
    }
#pragma endregion
#pragma endregion
#pragma region ColorSensor

    const std::string ColorSensor::REFL_CALIB_FILE_NAME_BASE = "reflection_values";
    const std::string ColorSensor::COL_CALIB_FILE_NAME_BASE = "color_values";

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
        load_col_calib_data();
        load_refl_calib_data();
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
        int8_t data;
        pread(_fd_bin_data, &data, sizeof(data), 0);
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
        uint8_t buffer[6];
        pread(_fd_bin_data, &buffer, sizeof(buffer), 0);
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
        pread(_fd_bin_data, &red, sizeof(red), 0);
        return red;
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t ColorSensor::get_green() const
    {
        int16_t green;
        pread(_fd_bin_data, &green, sizeof(green), 2);
        return green;
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t ColorSensor::get_blue() const
    {
        int16_t blue;
        pread(_fd_bin_data, &blue, sizeof(blue), 4);
        return blue;
    }
    int16_t ColorSensor::get_calibration_reflection_data()
    {
        ensure_mode(MODE_REF_RAW);
        int16_t val;
        pread(_fd_bin_data, &val, 2, 0);
        return val;
    }
    void ColorSensor::calibrate_colors()
    {
        Button::ButtonPress();
        Sound::speak("White");
        Button::ButtonPress();
        int16_t* raw = get_raw_data();
        _red_max = raw[0];
        _green_max = raw[1];
        _blue_max = raw[2];

        std::ofstream stream(Cache::CACHE_DIR_BASE + COL_CALIB_FILE_NAME_BASE + _port + ".txt");

        stream << _red_max << "\n" << _green_max << "\n" << _blue_max;
        stream.close();

        fprintf(stderr, "red: %d\ngreen: %d\nblue: %d\n", _red_max, _green_max, _blue_max);
    }
    void ColorSensor::calibrate_reflection()
    {
        Button::ButtonPress();
        Sound::speak("White");
        Button::ButtonPress();
        _white_value = get_calibration_reflection_data();
        Sound::speak("Black");
        Button::ButtonPress();
        _black_value = get_calibration_reflection_data();
        
        std::ofstream stream(Cache::CACHE_DIR_BASE + REFL_CALIB_FILE_NAME_BASE + _port + ".txt");

        stream << _white_value << "\n" << _black_value;
        stream.close();

        fprintf(stderr, "White: %d\nBlack: %d\n", _white_value, _black_value);
    }
    void ColorSensor::load_refl_calib_data()
    {
        std::ifstream stream(Cache::CACHE_DIR_BASE + "/" + REFL_CALIB_FILE_NAME_BASE + _port + ".txt");
        if(!stream.is_open())
        {
            fprintf(stderr, "WARNING: could not find refl_calib_data in: %s\n", (Cache::CACHE_DIR_BASE + "/" + REFL_CALIB_FILE_NAME_BASE + _port + ".txt").c_str());
            return;
        }
        std::string text;
        getline(stream, text);
        _white_value = std::stoi(text);
        getline(stream, text);
        _black_value = std::stoi(text);
    }
    void ColorSensor::load_col_calib_data()
    {
        std::ifstream stream(Cache::CACHE_DIR_BASE + "/" + COL_CALIB_FILE_NAME_BASE + _port + ".txt");
        if(!stream.is_open())
        {
            fprintf(stderr, "WARNING: could not find col_calib_data in: %s\n", (Cache::CACHE_DIR_BASE + "/" + COL_CALIB_FILE_NAME_BASE + _port + ".txt").c_str());
            return;
        }
        std::string text;
        getline(stream, text);
        _red_max = std::stoi(text);
        getline(stream, text);
        _green_max = std::stoi(text);
        getline(stream, text);
        _blue_max = std::stoi(text);
    }

    int ColorSensor::get_reflection()
    {
        int diff = _black_value - _white_value;
        return (_black_value - get_reflected_light_intensity()) * 100 / diff;
    }

    bool ColorSensor::is_color(Color color) const
    {
        return color.is_color(get_rgb());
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

    
    Motor::Motor(const std::string& port, const std::string& driver_name) : Device(port, "/sys/class/tacho-motor/motor", driver_name)
    {
        _max_speed = 1200;
        _count_per_rot = 360;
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
    Motor &Motor::run_timed(const int time_sp, const int speed_sp, const char *stop_action)
    {
        set_speed_sp(speed_sp);
        set_time_sp(time_sp);
        set_stop_action(stop_action);
        set_command(COMMAND_RUN_TIMED);
        return *this;
    }
    Motor &Motor::run_to_abs_pos(const int position_sp, const int speed_sp, const char *stop_action)
    {
        set_speed_sp(speed_sp);
        set_position_sp(position_sp);
        set_stop_action(stop_action);
        set_command(COMMAND_RUN_TO_ABS_POS);
        return *this;
    }
    Motor &Motor::run_to_rel_pos(const int position_sp, const int speed_sp, const char *stop_action)
    {
       set_speed_sp(speed_sp);
       set_position_sp(position_sp);
       set_stop_action(stop_action);
       set_command(COMMAND_RUN_TO_REL_POS);
       return *this;
    }
    bool Motor::wait(std::function<bool(const std::string &)> cond, int timeout)
    {
        struct pollfd pfd;
        pfd.fd = _fd_state;
        pfd.events = POLLIN;

        while (true) {
            int ret = poll(&pfd, 1, timeout);

            if (ret == 0) {
                // Timeout reached
                return false;
            } else if (ret < 0) {
                // Error occurred
                perror("poll");
                return false;
            }

            if (pfd.revents & POLLIN) {
                if (cond(get_state())) {
                    return true;
                }
            }
        }
    }

    bool Motor::wait_until_not_moving(int timeout)
    {
        return this->wait([this](const std::string& state) {
            return state.find(STATE_RUNNING) == std::string::npos || state.find(STATE_STALLED) != std::string::npos;
        }, timeout);
    }

    bool Motor::wait_until_not_moving2(int timeout)
    {
        struct pollfd pfd;
        pfd.fd = _fd_speed;
        pfd.events = POLLIN;

        while (true) {
            int ret = poll(&pfd, 1, timeout);

            if (ret == 0) {
                // Timeout reached
                return false;
            } else if (ret < 0) {
                // Error occurred
                perror("poll");
                return false;
            }

            if (pfd.revents & POLLIN) {
                if (get_speed() == 0) {
                    return true;
                }
            }
        }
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
    //     write_c_string("delay_on", buffer);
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
    //     write_c_string("delay_off", buffer);
    //     return *this;
    // }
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

    void PowerSupply::battery_check()
    {
        for (int i = 0; i < 3; i++)
        {
            if(battery.get_measured_volts() < MIN_VOLTAGE)
            {
                Sound::speak("low voltage", true);
            }
            else
            {
                break;
            }
        }
    }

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

    bool Button::process_all() 
    {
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
#pragma region Font


    Font::Font(const char *font_bits, const int letter_width, const int letter_height, const int res) :
    _font(font_bits),
    _letter_width(letter_width),
    _letter_height(letter_height),
    _res(res)
    {
    }

    Font Font::Large{large_font_bits, 16, 16, 32};
    Font Font::Normal(normal_font_bits, 8, 9);
    Font Font::Small(small_font_bits, 8, 8);


#pragma endregion
#pragma region Lcd

    Lcd::Lcd() :
        _fb(nullptr), _fbsize(0), _llength(0), _xres(0), _yres(0), _bpp(0)
    {
        init();
        set_font(&Font::Large);
        fill(0xFF);
    }
    Lcd::~Lcd() 
    {
        deinit();
    }
    void Lcd::fill(unsigned char pixel) 
    {
        if (_fb && _fbsize) 
        {
            memset(_fb, pixel, _fbsize);
        }
    }
    void Lcd::set_font(const Font* font)
    {
        _font = font;
    }
    void Lcd::display_text(const int32_t start_x, const int32_t start_y, const char* text, const uint32_t color) 
    {
        if (!_font) return;

        int overlap = 0;
        for (int32_t i = 0; text[i]; i++) {
            if (text[i] < ' ' || text[i] > 127) {
                continue; 
            }

            int32_t c_x = ((text[i] - ' ') % 16) * _font->_letter_width;
            int32_t c_y = ((text[i] - ' ') / 16) * _font->_letter_height;

            for (int32_t a = 0; a < _font->_letter_width; a++) {
                int32_t X = start_x + (i * _font->_letter_width + a) % (get_resolution_x() - start_x);
                overlap = (i * _font->_letter_width + a) / (get_resolution_x() - start_x);

                for (int32_t b = 0; b < _font->_letter_height; b++) {
                    int32_t Y = start_y + b + overlap * (_font->_letter_height + 3); // 3 is start_y margin between chars;
                    if (Y < 0 || Y >= get_resolution_y()) 
                    {
                        break;
                    }
                    if (_font->get_pixel(c_x + a, c_y + b)) 
                    {
                        set_pixel(X, Y, color); 
                    }
                }
            }
        }
    }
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

        _fb = (uint32_t*)mmap(NULL, _fbsize, PROT_READ|PROT_WRITE, MAP_SHARED, fbf, 0);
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
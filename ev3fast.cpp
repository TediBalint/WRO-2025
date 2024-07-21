#include "ev3fast.h"
#include <iostream>
#include <fstream> 
#include <unistd.h>
#include <fcntl.h>
#include <string>
#include <sstream>
#include <cstring>
#include <utility>
#include <stdexcept>

namespace ev3fast{
#pragma region Other Funcs
    std::string rstrip(const std::string& str) 
    {
        auto end = str.find_last_not_of(" \t\n\r\f\v");
        if (end == std::string::npos) {
            return "";
        }
        return str.substr(0, end + 1);
    }
    std::string get_file_content(const std::string& filePath)
    {
        std::ifstream _stream(filePath);
        std::stringstream buffer;
        buffer << _stream.rdbuf();
        std::string file_content = buffer.str();
        return file_content;
    }
    void sleep(const float time) 
    {
        usleep(time * 1000000);
    } 
#pragma endregion
#pragma region sensors
    constexpr char Sensor::EV3_TOUCH[];
    constexpr char Sensor::EV3_COLOR[];
    constexpr char Sensor::EV3_ULTRASONIC[];
    constexpr char Sensor::EV3_GYRO[];
    constexpr char Sensor::EV3_INFRARED[];

    constexpr char Sensor::_DIRECTORY_BASE[];

    const std::string Sensor::_DIRVER_NAME = "";

    const std::vector<std::pair<std::string, int>> Sensor::_PRE_OPENS = 
    {
        {"bin_data", O_RDONLY},
        {"bin_data_format", O_RDONLY},
        {"command", O_WRONLY},
        {"decimals", O_RDONLY},
        {"mode", O_RDWR},
        {"num_values", O_RDONLY},
        {"units", O_RDONLY}
    };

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

    
    
    

    // Sensor Stuff

    Sensor::Sensor(const std::string& port)
    {
        for (int i = 0; i < 10; i++)
        {
            std::string directory = Sensor::_DIRECTORY_BASE + std::to_string(i) + '/';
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
        
        pre_read();
        pre_open();
        _currentMode = get_file_content(_directory + "mode");
    }
    Sensor::~Sensor()
    {
        for (auto& pair : _fd) {
            close(pair.second);
        }
    }
    void Sensor::pre_open()
    {
        for (const auto& _pre_open : Sensor::_PRE_OPENS)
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
    void Sensor::pre_read()
    {
        _address = get_pre_read_string("address");
        _driver_name = get_pre_read_string("driver_name");
        _modes = get_pre_read_string("modes");
    }
    std::string Sensor::get_pre_read_string(const std::string& attr_name) const
    {
        std::string line;
        std::ifstream _stream(_directory + attr_name);  
        std::getline(_stream, line);
        _stream.close();
        return rstrip(line);
    }

    void Sensor::writeString(const std::string& path, const char* c_string)
    {
        write(_fd.find(path)->second, c_string, strlen(c_string));
    }
    std::string Sensor::readString(int fd, size_t size) const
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
        return stoi(get_value());
    }

    // only works if num format is correct
    float Sensor::get_float_value() 
    {
        return stof(get_value());
    }
#pragma endregion
#pragma region GyroSensor
    const std::string GyroSensor::_DIRVER_NAME = "lego-ev3-gyro";

    constexpr char GyroSensor::MODE_GYRO_ANG[];
    constexpr char GyroSensor::MODE_GYRO_CAL[];
    constexpr char GyroSensor::MODE_GYRO_FAS[];
    constexpr char GyroSensor::MODE_GYRO_G_A[];
    constexpr char GyroSensor::MODE_GYRO_RATE[];
    constexpr char GyroSensor::MODE_TILT_ANG[];
    constexpr char GyroSensor::MODE_TILT_RATE[];

    // IMPORTANT to ensure before that mode is MODE_GYRO_ANG
    GyroSensor::GyroSensor(const std::string& port) : Sensor(port)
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
        sleep(1.5f);
    }
    void GyroSensor::ensure_mode(const char* mode)
    {
        if(_currentMode.c_str() != mode)
        {
            set_mode(mode);
        }
    }
#pragma endregion
#pragma region 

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

    const std::string Motor::_DIRVER_NAME = "lego-ev3-gyro";

    const std::vector<std::pair<std::string, int>> Motor::PRE_OPENS = {
        {"command", O_WRONLY},
        {"duty_cycle", O_RDONLY},
        {"duty_cycle_sp", O_RDWR},
        {"polarity", O_RDWR},
        {"position", O_RDWR},
        {"position_sp", O_RDWR},
        {"ramp_down_sp", O_RDWR},
        {"ramp_up_sp", O_RDWR},
        {"speed", O_RDONLY},
        {"speed_sp", O_RDWR},
        {"state", O_RDONLY},
        {"stop_action", O_RDWR},
        {"time_sp", O_RDWR}
    };

    void Motor::make_speed_sp_table()
    {
        for (int i = 0; i < 1600; i++)
        {
            speed_sp_table.emplace_back(std::to_string(i), std::to_string(-i));
        }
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
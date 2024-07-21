#include "ev3fast.h"
#include <iostream>
#include <fstream> 
#include <unistd.h>
#include <fcntl.h>
#include <string>
#include <utility>
#include <stdexcept>

namespace ev3fast{

    constexpr char Sensor::EV3_TOUCH[];
    constexpr char Sensor::EV3_COLOR[];
    constexpr char Sensor::EV3_ULTRASONIC[];
    constexpr char Sensor::EV3_GYRO[];
    constexpr char Sensor::EV3_INFRARED[];

    constexpr char Sensor::DIRECTORY_BASE[];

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
            std::string directory = Sensor::DIRECTORY_BASE + std::to_string(i) + '/';
            if(port != NULL)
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

    std::vector<char> Sensor::get_bin_data(const std::string& format = "") const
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
    std::string Sensor::get_bin_data_format() const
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
    int Sensor::get_decimals() const 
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
    int Sensor::get_num_values() const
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
    std::string Sensor::get_units() const
    {
        if(_units_mode != _currentMode)
        {
            int fd = _fd.find("units")->second; // maybe lseek in num_values?
            lseek(fd, 0, SEEK_SET);
            _units = std::stoi(rstrip(readString(fd, 10)));
            _units_mode = _currentMode;
        }
        return _units;
    }
    std::string Sensor::get_value(int n = 0) const
    {
        std::pair<std::string, std::pair<int, std::string>> format = Sensor::_BYTES_FMT.find(get_bin_data_format());
        int fd = _fd.find("bin_data")->second;
        
        int startByte = n * format.first;
        lseek(fd, startByte, SEEK_SET);
        int endByte = startByte + format.first;
        // Assume binary format is same as size of values
        return readString(fd, endByte - startByte);
    }
    int Sensor::get_int_value() const // only works if num format is correct
    {
        return stoi(get_value());
    }
    float Sensor::get_float_value() const // only works if num format is correct
    {
        return stof(get_value());
    }

    // GyroSensor

    const std::string GyroSensor::_DIRVER_NAME = "lego-ev3-gyro";

    constexpr char GyroSensor::MODE_GYRO_ANG[] = "GYRO-ANG";
    constexpr char GyroSensor::MODE_GYRO_CAL[] = "GYRO-CAL";
    constexpr char GyroSensor::MODE_GYRO_FAS[] = "GYRO-FAS";
    constexpr char GyroSensor::MODE_GYRO_G_A[] = "GYRO-G&A";
    constexpr char GyroSensor::MODE_GYRO_RATE[] = "GYRO-RATE";
    constexpr char GyroSensor::MODE_TILT_ANG[] = "TILT-ANGLE";
    constexpr char GyroSensor::MODE_TILT_RATE[] = "TILT-RATE";

    GyroSensor::GyroSensor(const std::string& port)
    {

    }
}
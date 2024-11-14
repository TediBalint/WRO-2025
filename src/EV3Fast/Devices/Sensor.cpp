#include "Sensor.h"
#include "EV3Fast/Funcs.h"

namespace ev3fast
{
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
}
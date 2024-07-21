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
#include <fstream>
#include <chrono>
#include <sstream>

namespace ev3fast{

constexpr char INPUT_1[]  = "ev3-ports:in1";  //!< Sensor port 1
constexpr char INPUT_2[]  = "ev3-ports:in2";  //!< Sensor port 2
constexpr char INPUT_3[]  = "ev3-ports:in3";  //!< Sensor port 3
constexpr char INPUT_4[]  = "ev3-ports:in4";  //!< Sensor port 4

constexpr char OUTPUT_A[] = "ev3-ports:outA"; //!< Motor port A
constexpr char OUTPUT_B[] = "ev3-ports:outB"; //!< Motor port B
constexpr char OUTPUT_C[] = "ev3-ports:outC"; //!< Motor port C
constexpr char OUTPUT_D[] = "ev3-ports:outD"; //!< Motor port D

std::string rstrip(const std::string& str);
std::string get_file_content(const std::string& filePath);

// time in seconds
void sleep(const float time);

class Sensor
{
    private:
        void pre_open();
        void pre_read();
        std::string get_pre_read_string(const std::string& attr_name) const;
    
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
        std::string _units;
        std::string _bin_data_format;
        
        void writeString(const std::string& path, const char* c_string);
        std::string readString(int fd, size_t size) const;
        
    public:
        

        static constexpr char EV3_TOUCH[]      = "lego-ev3-touch";
        static constexpr char EV3_COLOR[]      = "lego-ev3-color";
        static constexpr char EV3_ULTRASONIC[] = "lego-ev3-us";
        static constexpr char EV3_GYRO[]       = "lego-ev3-gyro";
        static constexpr char EV3_INFRARED[]   = "lego-ev3-ir";

        static constexpr char _DIRECTORY_BASE[] = "/sys/class/lego-sensor/sensor";
        
        static const std::vector<std::pair<std::string, int>> _PRE_OPENS;    
        static const std::unordered_map<std::string, std::pair<int, std::string>> _BYTES_FMT; 

        Sensor(const std::string& port);
        ~Sensor();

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
};
    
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

        int16_t get_angle() const;
        int16_t get_rate() const;
        std::pair<int16_t, int16_t> get_angle_and_rate() const;
        void calibrate_angle();
        void ensure_mode(const char* mode);
        
    };
    

class Motor
{
    private:
        static const std::vector<std::pair<std::string, int>> PRE_OPENS;
        static constexpr char _DIRECTORY_BASE[] = "/sys/class/tacho-motor/motor";
        std::vector<std::pair<std::string, std::string>> speed_sp_table;
        void make_speed_sp_table();

    protected:
        static const std::string _DIRVER_NAME;
        
    public:
        static constexpr char COMMAND_RESET[] = "reset";
        static constexpr char COMMAND_RUN_DIRECT[] = "run-direct";
        static constexpr char COMMAND_RUN_FOREVER[] = "run-forever";
        static constexpr char COMMAND_RUN_TIMED[] = "run-timed";
        static constexpr char COMMAND_RUN_TO_ABS_POS[] = "run-to-abs-pos";
        static constexpr char COMMAND_RUN_TO_REL_POS[] = "run-to-rel-pos";
        static constexpr char COMMAND_STOP[] = "stop";
        
        static constexpr char ENCODER_POLARITY_INVERSED[] = "inversed";
        static constexpr char ENCODER_POLARITY_NORMAL[] = "normal";
        static constexpr char POLARITY_INVERSED[] = "inversed";
        static constexpr char POLARITY_NORMAL[] = "normal";
        
        static constexpr char STATE_HOLDING[] = "holding";
        static constexpr char STATE_OVERLOADED[] = "overloaded";
        static constexpr char STATE_RAMPING[] = "ramping";
        static constexpr char STATE_RUNNING[] = "running";
        static constexpr char STATE_STALLED[] = "stalled";
        
        static constexpr char STOP_ACTION_BRAKE[] = "brake";
        static constexpr char STOP_ACTION_COAST[] = "coast";
        static constexpr char STOP_ACTION_HOLD[] = "hold";
};

class Stopwatch {
    public:
        Stopwatch();

        void start();
        void stop();
        void reset();
        double elapsedSeconds() const;

    private:
        bool running;
        std::chrono::time_point<std::chrono::steady_clock> startTime;
        std::chrono::duration<double> elapsed;
    };


}
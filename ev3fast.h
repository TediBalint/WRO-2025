#pragma once

#include <map>
#include <set>
#include <vector>
#include <algorithm>
#include <unordered_map>
#include <functional>
#include <memory>
#include <chrono>

// arm-linux-gnueabi-g++ -o main test.cpp ev3fast.cpp

namespace ev3fast
{

#pragma region Constants
constexpr char INPUT_1[]  = "ev3-ports:in1";  //!< Sensor port 1
constexpr char INPUT_2[]  = "ev3-ports:in2";  //!< Sensor port 2
constexpr char INPUT_3[]  = "ev3-ports:in3";  //!< Sensor port 3
constexpr char INPUT_4[]  = "ev3-ports:in4";  //!< Sensor port 4

constexpr char OUTPUT_A[] = "ev3-ports:outA"; //!< Motor port A
constexpr char OUTPUT_B[] = "ev3-ports:outB"; //!< Motor port B
constexpr char OUTPUT_C[] = "ev3-ports:outC"; //!< Motor port C
constexpr char OUTPUT_D[] = "ev3-ports:outD"; //!< Motor port D

#pragma endregion
#pragma region Other Functions
std::string rstrip(const std::string& str);
char* rstrip(const char* str);
std::string get_file_content(const std::string& filePath);

// time in seconds

void sleep(const double time);
void sleep(const int time);
std::string get_memory_usage();
std::string get_total_memory();
std::string get_cpu_info();
#pragma endregion
#pragma region Class Headers

class Device 
{
    public:
        Device(const std::string& port, const std::string& dir_base, const std::string& driver_name);
        Device(const std::string& name, const std::string& dir_base, const std::string& driver_name, const std::map<std::string, std::set<std::string>> &match);
        Device(const std::string& directory, const std::string& driver_name);
        virtual ~Device();
    protected:
        std::string _DIRECTORY_BASE;
        std::string _DRIVER_NAME;

        int open_fd(const std::string& name, const int flag);

        virtual void pre_read();
        std::string get_pre_read_string(const std::string& attr_name) const;
        int get_pre_read_int(const std::string& attr_name) const;

        void writeString(const int fd, const char* c_string);
        std::string readString(int fd, size_t size) const;
        char* read_c_string(int fd, size_t size) const;

        std::string _directory;

        // Replace with your actual class attributes
        std::string _address;
        std::string _driver_name;   
    private:
        void connect(const std::string &dir, const std::string &pattern, const std::map<std::string, std::set<std::string>> &match) noexcept;
        void connect(const std::string& port);
};

class Sensor : public Device
{    
    
    protected:        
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
    
class GyroSensor : public Sensor 
{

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
        
    };

class ColorSensor : public Sensor
{
    protected:
        static const std::string _DIRVER_NAME;

        int _red_max;
        int _green_max;
        int _blue_max;

    public:
        static constexpr char MODE_COL_REFLECT[] = "COL-REFLECT";
        static constexpr char MODE_COL_AMBIENT[] = "COL-AMBIENT";
        static constexpr char MODE_COL_COLOR[] = "COL-COLOR";
        static constexpr char MODE_REF_RAW[] = "REF-RAW";
        static constexpr char MODE_RGB_RAW[] = "RGB-RAW";

        static constexpr int COLOR_NOCOLOR = 0;
        static constexpr int COLOR_BLACK = 1;
        static constexpr int COLOR_BLUE = 2;
        static constexpr int COLOR_GREEN = 3;
        static constexpr int COLOR_YELLOW = 4;
        static constexpr int COLOR_RED = 5;
        static constexpr int COLOR_WHITE = 6;
        static constexpr int COLOR_BROWN = 7;

        static const std::array<std::string, 8> COLORS;        

        ColorSensor(const std::string& port);

        int8_t get_color_value() const;
        
        int8_t get_reflected_light_intensity();
        int8_t get_ambient_light_intensity();
        int8_t get_color();
        std::string get_color_name();

        int16_t* get_raw_data() const;
        int16_t* get_rgb() const;

        int16_t get_red() const;
        int16_t get_green() const;
        int16_t get_blue() const;

        void calibrate_white();

       


        
};

class Motor : public Device
{

    private:
        static constexpr double _ANGLE_TO_CM = 20.454545; // 360 / 17.6
        static void cache_speed_sp_table();
        static std::vector<std::pair<const char*, const char*>> speed_sp_table;
        static bool cached;

        int _fd_command;
        int _fd_duty_cycle;
        int _fd_duty_cycle_sp;
        int _fd_polarity;
        int _fd_position;
        int _fd_position_sp;
        int _fd_ramp_down_sp;
        int _fd_ramp_up_sp;
        int _fd_speed;
        int _fd_speed_sp;
        int _fd_state;
        int _fd_stop_action;
        int _fd_time_sp;

        double _max_rps;
        double _max_rpm;
        double _max_dps;
        double _max_dpm;

        // pre_reads
        std::string _commands;
        int _count_per_rot;
        int _count_per_m;
        int _full_travel_count;        
        int _max_speed;
        std::string _stop_actions;

        int _position_fd;

    protected:
        void pre_read() override;
        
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

        Motor(const std::string& port, const std::string& driver_name);
        ~Motor() override;


        Motor& set_command(const char* value);

        int get_duty_cycle() const;

        int get_duty_cycle_sp() const;
        Motor& set_duty_cycle_sp(const int value);

        bool is_holding() const;
        bool is_overloaded() const;
        bool is_ramping() const;
        bool is_running() const;
        bool is_stalled() const;

        std::string get_state() const;

        std::string get_polarity() const;
        Motor& set_polarity(const char* value);

        long int get_position_angle() const;
        Motor& set_position_angle(const int value);

        double get_position_cm() const;
        Motor& set_position_cm(const double value);

        int get_position_sp() const;
        Motor& set_position_sp(const int value);

        int get_ramp_down_sp() const;
        Motor& set_ramp_down_sp(const int value);

        int get_ramp_up_sp() const;
        Motor& set_ramp_up_sp(const int value);

        int get_speed() const;

        int get_speed_sp() const;
        Motor& set_speed_sp(const int value);   

        std::string get_stop_action() const;
        Motor& set_stop_action(const char* value);

        int get_time_sp() const;
        Motor& set_time_sp(const int value);

        Motor& reset();
        Motor& run_direct();
        Motor& run_forever();
        Motor& run_timed(const int speed_sp, const int time_sp, const char* stop_action = STOP_ACTION_BRAKE);
        Motor& run_to_abs_pos(const int speed_sp, const int position_sp, const char* stop_action = STOP_ACTION_BRAKE);
        Motor& run_to_rel_pos(const int speed_sp, const int position_sp, const char* stop_action = STOP_ACTION_BRAKE);
        Motor& stop(const char* stop_action = "");

        // missing wait, wait_until, wait_until_not_moving
        // run_forever_async?, stop_async?
        
};
class MediumMotor : public Motor
{
    public:
        MediumMotor(const std::string& port);
};

class Led : public Device
{
   
    private:
        int _fd_max_brightness;
        int _fd_brightness;
        int _fd_trigger;
        int _fd_delay_on;
        int _fd_delay_off;

    public:
        Led(const std::string& name);
        ~Led() override;

        int get_max_brightness() const;

        int get_brightness() const;
        Led& set_brightness(const int value);

        std::string get_triggers() const;

        std::string get_trigger() const;
        Led& set_trigger(const char* value);
            
        // int get_delay_on() const;
        // Led& set_delay_on(const int value);

        // int get_delay_off() const;
        // Led& set_delay_off(const int value);

        double get_brightness_pct() const;
        Led& set_brightness_pct(const double value);

        void on();
        void off();

        // void flash(const unsigned on_ms, const unsigned off_ms);

        static void all_off();
        static void set_all(const int red, const int green);

        static Led red_left;
        static Led red_right;
        static Led green_left;
        static Led green_right;
        
};

class PowerSupply : public Device
{
    private:
        int _fd_current_now;
        int _fd_voltage_now;
        int _fd_voltage_max_design;
        int _fd_voltage_min_design;
        int _fd_technology;
        int _fd_type;
    public:
        PowerSupply();
        ~PowerSupply() override;
        int get_measured_current() const;
        int get_measured_voltage() const;

        int get_max_voltage() const;
        int get_min_voltage() const;
        
        std::string get_technology() const;
        std::string get_type() const;

        double get_measured_amps() const;
        double get_measured_volts() const;

        static PowerSupply battery;
};

class Button
{
    public:
        Button(int bit);

        bool pressed() const;

        std::function<void(bool)> onclick;

        bool process();

        static Button back;
        static Button left;
        static Button right;
        static Button up;
        static Button down;
        static Button enter;

        static bool process_all();

    private:
        int _bit;
        bool _state = false;
        std::vector<unsigned long> _buf;

        struct file_descriptor {
            int _fd;

            file_descriptor(const char *path, int flags);
            ~file_descriptor();
            operator int() { return _fd; }
        };

        std::shared_ptr<file_descriptor> _fd;
};

class Sound 
{
    public:
        static void beep(const std::string &args = "", bool bSynchronous = false);
        static void tone(float frequency, float ms, bool bSynchronous = false);
        static void tone(const std::vector< std::vector<float> > &sequence, bool bSynchronous = false);
        static void play(const std::string &soundfile, bool bSynchronous = false);
        static void speak(const std::string &text, bool bSynchronous = false);
};

class Lcd 
{
    public:
        Lcd();
        ~Lcd();

        bool is_available() const { return _fb != nullptr; }

        uint32_t get_resolution_x()   const { return _xres; }
        uint32_t get_resolution_y()   const { return _yres; }
        uint32_t get_bits_per_pixel() const { return _bpp; }

        uint32_t get_frame_buffer_size() const { return _fbsize; }
        uint32_t get_line_length()       const { return _llength; }

        unsigned char *get_frame_buffer() { return _fb; }

        void fill(unsigned char pixel);

    protected:
        void init();
        void deinit();

    private:
        unsigned char *_fb;
        uint32_t _fbsize;
        uint32_t _llength;
        uint32_t _xres;
        uint32_t _yres;
        uint32_t _bpp;
};

class Stopwatch 
{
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
#pragma endregion

}
#pragma once

#include <map>
#include <set>
#include <vector>
#include <algorithm>
#include <unordered_map>
#include <functional>
#include <unistd.h>
#include <cstring>
#include <mutex>
#include <condition_variable>
#include "math.h"

// arm-linux-gnueabi-g++ -Wno-psabi -o main GyroSensorTest.cpp ev3fast.cpp robot.cpp

namespace ev3fast
{

#pragma region Constants
constexpr int CACHE_SIZE = 10000;
constexpr char INPUT_1[]  = "ev3-ports:in1";  // Sensor port 1
constexpr char INPUT_2[]  = "ev3-ports:in2";  // Sensor port 2
constexpr char INPUT_3[]  = "ev3-ports:in3";  // Sensor port 3
constexpr char INPUT_4[]  = "ev3-ports:in4";  // Sensor port 4

constexpr char OUTPUT_A[] = "ev3-ports:outA"; // Motor port A
constexpr char OUTPUT_B[] = "ev3-ports:outB"; // Motor port B
constexpr char OUTPUT_C[] = "ev3-ports:outC"; // Motor port C
constexpr char OUTPUT_D[] = "ev3-ports:outD"; // Motor port D

#pragma endregion
#pragma region Other Functions

std::string rstrip(const std::string& str);
char* rstrip(const char* str);
std::vector<std::string> split(const std::string &s, char delimiter);
std::string join(const std::vector<int>& vec, const std::string& delimiter);
std::string get_file_content(const std::string& filePath);
// time in seconds
void sleep(const double time);
void sleep(const int time);
std::string get_memory_usage();
std::string get_total_memory();
void print_memory_info();
std::string get_cpu_info();
int fast_atoi( const char * str );
bool is_numeric(const std::string& str);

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

        inline void write_c_string(const int fd, const char* c_string){write(fd, c_string, strlen(c_string));}
       
        std::string readString(int fd, size_t size, int startByte = 0) const;
        char* read_c_string(int fd, size_t size, int startByte = 0) const;

        std::string _directory;

        std::string _address;
        std::string _driver_name;   

        bool _is_openable = true;
    private:
        
        void connect(const std::string &dir, const std::string &pattern, const std::map<std::string, std::set<std::string>> &match) noexcept;
        void connect(const std::string& port);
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
        // in microamps
        inline int get_measured_current() const
        {
            return fast_atoi(read_c_string(_fd_current_now, 10));
        }
        // in microvolts
        inline int get_measured_voltage() const
        {
            return fast_atoi(read_c_string(_fd_voltage_now, 10));
        }
        inline int get_max_voltage() const
        {
            return fast_atoi(read_c_string(_fd_voltage_max_design, 10));
        }
        inline int get_min_voltage() const
        {
            return fast_atoi(read_c_string(_fd_voltage_min_design, 10));
        }
        inline std::string get_technology() const
        {
            return readString(_fd_technology, 10);
        }
        inline std::string get_type() const
        {
            return readString(_fd_type, 10);
        }
        inline double get_measured_amps() const
        {
            return static_cast<double>(get_measured_current()) / 1000000.0;
        }
        inline double get_measured_volts() const
        {
            return static_cast<double>(get_measured_voltage()) / 1000000.0;
        }

        void battery_check();
        static PowerSupply battery;
        static constexpr const double MIN_VOLTAGE = 7.7;
};
class Cache
{
    public:
        static const std::string CACHE_DIR_BASE;
        static const std::string ANLGE_SPEED_DIFF_FILE_NAME;
        static void make_int_char_cache_table(const int size);

        static bool is_valid_line(std::string& line);
        static void make_angle_speed_diff_table();
        static void ensure_angle_speed_diff_table();
        static void set_closest_not_null_speed_diff(const int index);

        static inline const char* get_cached_char(const int value)
        {
            if(value >= 0)
            {
                return int_to_char_table[value].first;
            }
            else
            {
                return int_to_char_table[-value].second;
            }
        }
        // 7.7 is minimum voltage, * 10 at the end is to convert from tenth to whole number 
        static inline const int get_index_from_volts(const double measured_volts){return std::min(static_cast<int>(angle_speed_diff_table.size() - 1), static_cast<int>((round(measured_volts * 10 ) / 10 - PowerSupply::MIN_VOLTAGE) * 10));}

        // caches value for every 10 multiply (0, 10, 20, 30.. 3200) as max speed is 1600 (max speed diff is 2 * 1600)
        //
        // you can acces the corresponding values if you DIVIDE THESE BY 10 (0,1,2,3, 320)
        //
        // this function however does that for you
        static inline const double get_angle_speed_diff(const int speed_diff)
        {
            return  ((speed_diff < 0) ? -1 : (speed_diff > 0)) * angle_speed_diff_table[get_index_from_volts(PowerSupply::battery.get_measured_volts())][abs(speed_diff / 10)];
        }
    private:
        static std::vector<std::pair<const char*, const char*>> int_to_char_table;
        static std::vector<std::vector<double>> angle_speed_diff_table;

};
class Sensor : public Device
{    
    
    protected:
        std::string _port;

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
    private:
        static const std::string _DIRVER_NAME;
        double _offset;
        double _angle = 0.0;
        std::mutex _angle_mutex;
        std::condition_variable _cv;
        bool _updated = false;

    public:
        static constexpr char MODE_GYRO_ANG[] = "GYRO-ANG";
        static constexpr char MODE_GYRO_CAL[] = "GYRO-CAL";
        static constexpr char MODE_GYRO_FAS[] = "GYRO-FAS";
        static constexpr char MODE_GYRO_G_A[] = "GYRO-G&A";
        static constexpr char MODE_GYRO_RATE[] = "GYRO-RATE";
        static constexpr char MODE_TILT_ANG[] = "TILT-ANGLE";
        static constexpr char MODE_TILT_RATE[] = "TILT-RATE";

        GyroSensor(const std::string& port);
        int16_t get_angle_raw() const;
        int16_t get_rate() const;
        std::pair<int16_t, int16_t> get_angle_and_rate() const;
        int16_t get_fast_rate() const;

        void calibrate_angle();
        
        inline void set_angle(const double angle)
        {
            std::lock_guard<std::mutex> lock(_angle_mutex);
            _angle = angle - _offset;
            _updated = true;
            _cv.notify_all();
        }
        inline double get_angle() 
        {
            std::unique_lock<std::mutex> lock(_angle_mutex);
            _cv.wait(lock, [this]() {return _updated;});
            _updated = false;
            return _angle;
        }
        inline void calibrate_on_wall(){_offset = get_rounded_angle(90) - get_angle();}
        inline int get_rounded_angle(const int round_to_next_angle) {return std::round(get_angle() / round_to_next_angle) * round_to_next_angle;}
       
    };
class Interval
{
    
    private:
        const int _start;
        const int _end;

    public:
        Interval(const int start, const int end);
        inline bool contains(const int num) const
        {
            return num > _start && num < _end;
        }

};
class Color
{
    private:
        const Interval _red;
        const Interval _green;
        const Interval _blue;
    
    public:
        Color(const Interval red, const Interval green, const Interval blue);
        Color(const int red, const int green, const int blue, const int offset);
        Color(const int red_start, const int red_end, const int green_start, const int green_end, const int blue_start, const int blue_end);

        inline bool is_color(const int red, const int green, const int blue) const
        {
            return _red.contains(red) && _green.contains(green) && _blue.contains(blue);
        }
        inline bool is_color(int16_t *rgb)
        {
            return _red.contains(rgb[0]) && _green.contains(rgb[1]) && _blue.contains(rgb[0]);
        }
};
class ColorSensor : public Sensor
{
    
    private:
        static const std::string REFL_CALIB_FILE_NAME_BASE;
        static const std::string COL_CALIB_FILE_NAME_BASE;
        static const std::string _DIRVER_NAME;

        int _white_value;
        int _black_value;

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

        int16_t get_calibration_reflection_data();
        void calibrate_colors();
        void calibrate_reflection();

        void load_refl_calib_data();
        void load_col_calib_data();

        int get_reflection();

        bool is_color(const Color color) const;


        
};

class Motor : public Device
{

    private:
        
        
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

        size_t _position_length;
        const char* _position_addr;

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

    protected:
        void pre_read() override;
        
    public:
        static constexpr double _ANGLE_TO_CM = 20.454545; // 360 / 17.6
        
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

        inline Motor& set_command(const char *command)
        {        
            write_c_string(_fd_command, command);
            return *this;
        }

        inline int get_duty_cycle() const
        {
            return fast_atoi(read_c_string(_fd_duty_cycle, 4));
        }
        
        inline int get_duty_cycle_sp() const
        {
            return fast_atoi(read_c_string(_fd_duty_cycle_sp, 4));
        }
        inline Motor& set_duty_cycle_sp(const int value)
        {
            write_c_string(_fd_duty_cycle_sp, Cache::get_cached_char(value));
            return *this;
        }

        inline bool is_holding() const
        {
            return get_state().find(STATE_HOLDING) != std::string::npos;
        }
        inline bool is_overloaded() const
        {
            return get_state().find(STATE_OVERLOADED) != std::string::npos;
        }
        inline bool is_ramping() const
        {
        return get_state().find(STATE_RAMPING) != std::string::npos;
        }
        inline bool is_running() const
        {
            return get_state().find(STATE_RUNNING) != std::string::npos;
        }
        inline bool is_stalled() const
        {
            return get_state().find(STATE_STALLED) != std::string::npos;
        }

        inline std::string get_state() const
        {
            return readString(_fd_state, 15);
        }

        inline std::string get_polarity() const
        {
            return readString(_fd_polarity, 15);
        }
        inline Motor& set_polarity(const char *value)
        {
            write_c_string(_fd_polarity, value);
            return *this;
        } 

        inline int get_position_angle() const {return fast_atoi(read_c_string(_fd_position, 8));}
        inline Motor& set_position_angle(const int value)
        {
            write_c_string(_fd_position, Cache::get_cached_char(value));
            return *this;
        }
        inline Motor& reset_position()
        {
            write_c_string(_fd_position, "0");
        }
        
        inline Motor& set_position_cm(const double value)
        {
            return set_position_angle(value * _ANGLE_TO_CM);
        }
        inline double get_position_cm() const
        {
            return get_position_angle() / _ANGLE_TO_CM;
        }

        inline int get_position_sp() const{return fast_atoi(read_c_string(_fd_position_sp, 8));}
        inline Motor& set_position_sp(const int value)
        {
            write_c_string(_fd_position_sp, Cache::get_cached_char(value));
            return *this;
        }

        inline int get_ramp_down_sp() const
        {
            return fast_atoi(read_c_string(_fd_ramp_down_sp, 5));
        }
        inline Motor& set_ramp_down_sp(const int value)
        {
            write_c_string(_fd_ramp_down_sp, Cache::get_cached_char(value));
            return *this;
        }

        inline int get_ramp_up_sp() const
        {
            return fast_atoi(read_c_string(_fd_ramp_up_sp, 5));
        }
        inline Motor& set_ramp_up_sp(const int value)
        {
            write_c_string(_fd_ramp_up_sp, Cache::get_cached_char(value));
            return *this;
        } 

        inline int get_speed() const
        {
            return fast_atoi(read_c_string(_fd_speed, 5));
        }

        inline int get_speed_sp() const 
        {
            return fast_atoi(read_c_string(_fd_speed_sp, 5));
        }
        inline Motor& set_speed_sp(const int value)
        {
            write_c_string(_fd_speed_sp, Cache::get_cached_char(value));
            return *this;
        }

        inline std::string get_stop_action() const
        {
            return readString(_fd_stop_action, 10);
        }
        inline Motor& set_stop_action(const char *value)
        {
            write_c_string(_fd_stop_action, value);
            return *this;
        }

        inline int get_time_sp() const
        {
            return fast_atoi(read_c_string(_fd_position_sp, 5));
        }
        inline Motor& set_time_sp(const int value)
        {
            write_c_string(_fd_time_sp, Cache::get_cached_char(value));
            return *this;
        }
        inline int get_angles_left(const int distance_angle) const
        {
            return abs(distance_angle) - abs(get_position_angle());
        }
        inline double get_cm_left(const double distance_cm) const
        {
            return abs(distance_cm) - abs(get_position_cm());
        }
        inline Motor& reset()
        {
            set_command(COMMAND_RESET);
            return *this;
        }
        inline Motor& run_direct()
        {
            set_command(COMMAND_RUN_DIRECT);
            return *this;
        }
        inline Motor& run_forever()
        {
            set_command(COMMAND_RUN_FOREVER);
            return *this;
        }
        inline Motor& run_forever(const int speed_sp)
        {
            set_speed_sp(speed_sp);
            set_command(COMMAND_RUN_FOREVER);
            return *this;
        }
        inline Motor& run_timed()
        {
            set_command(COMMAND_RUN_TIMED);
            return *this;
        }
        inline Motor& run_to_abs_pos()
        {
            set_command(COMMAND_RUN_TO_ABS_POS);
            return *this;
        }
        inline Motor& run_to_rel_pos()
        {
            set_command(COMMAND_RUN_TO_REL_POS);
            return *this;
        }

        Motor& run_timed(const int time_sp, const int speed_sp, const char* stop_action = STOP_ACTION_BRAKE);
        Motor& run_to_abs_pos(const int position_sp,const int speed_sp, const char* stop_action = STOP_ACTION_BRAKE);
        Motor& run_to_rel_pos( const int position_sp, const int speed_sp, const char* stop_action = STOP_ACTION_BRAKE);
        bool wait(std::function<bool(const std::string&)> cond, int timeout = -1);
        bool wait_until_not_moving(int timeout = -1);
        bool wait_until_not_moving2(int timeout = -1);

        inline Motor& stop(const char *stop_action)
        {
            set_stop_action(stop_action);
            set_command(COMMAND_STOP);
            return *this;
        }
        inline Motor& stop()
        {
            set_command(COMMAND_STOP);
            return *this;
        }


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

        inline int get_max_brightness() const
        {
            return fast_atoi(read_c_string(_fd_max_brightness, 4));
        }

        inline int get_brightness() const
        {
            return fast_atoi(read_c_string(_fd_brightness, 4));
        }
        inline Led& set_brightness(const int value)
        {
            write_c_string(_fd_brightness, Cache::get_cached_char(value));
            return *this;
        }

        inline std::string get_triggers() const
        {
            return rstrip(readString(_fd_trigger, 100));
        }

        inline std::string get_trigger() const
        {
            return readString(_fd_trigger, 10);
        }
        inline Led& set_trigger(const char* value)
        {
            write_c_string(_fd_trigger, value);
            return *this;
        }
            
        // int get_delay_on() const;
        // Led& set_delay_on(const int value);

        // int get_delay_off() const;
        // Led& set_delay_off(const int value);

        inline double get_brightness_pct() const
        {
            return static_cast<double>(get_brightness()) / get_max_brightness();
        }
        inline Led& set_brightness_pct(double value)
        {
            return set_brightness(value * get_max_brightness());
        }

        inline void on()
        {
            set_brightness(get_max_brightness()); 
        }
        inline void off()
        {
            set_brightness(0);
        }

        // void flash(const unsigned on_ms, const unsigned off_ms);

        static void all_off();
        static void set_all(const int red, const int green);

        static Led red_left;
        static Led red_right;
        static Led green_left;
        static Led green_right;
        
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

        inline static void ButtonPress()
        {   
            while (!enter.pressed())
            {
            }
        }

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

class Font
{
    public:
        Font(const char* font_bits, const int letter_width, const int letter_height, const int res = 16);
        
        const int _letter_width;
        const int _letter_height;
        const int _res; // dont know what this is

        inline bool get_pixel(int x, int y) const
        {
            return (_font[(x >> 3) + (y * _res)] & (1 << (x & 7))) >> (x & 7);
        }

        static Font Large;
        static Font Normal;
        static Font Small;

    private:
        const char* _font;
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

        uint32_t *get_frame_buffer() { return _fb; }

        void fill(unsigned char pixel);
        void set_font(const Font* font);

        inline void set_pixel(const int32_t x, const int32_t y, const uint32_t color)
        {
            // fprintf(stderr, "x = %d y = %d index = %d\n",x, y,x + y * (get_line_length() / (get_bits_per_pixel() / 16)));
            _fb[x + y * (get_line_length() / (get_bits_per_pixel() / 8))] = color;
        }
        void display_text(const int32_t x, const int32_t y, const char* text, const uint32_t color = 0x00000000);

    protected:
        void init();
        void deinit();

    private:
        uint32_t *_fb;
        uint32_t _fbsize;
        uint32_t _llength;
        uint32_t _xres;
        uint32_t _yres;
        uint32_t _bpp;

        const Font* _font;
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
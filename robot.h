#pragma once

#include "ev3fast.h"
#include <string>
#include <fstream>

using namespace ev3fast;
using namespace std;

namespace Robot
{

class MoveMotors
{
    public:
        MediumMotor leftMotor;
        MediumMotor rightMotor;

        MoveMotors(const string& left_motor_port, const string& right_motor_port);
        void RunBothMotors(const int left_speed, const int right_speed);
        void SleepUntilAbsSpeed(const int speed, const int offset = 5) const;
        
        void SetStopAction(const char* stop_action); 
        void StopBothMotors();
        void StopBothMotors(const char* stop_action);
        
        void SetRamp(int ramp_up, int ramp_down);
        void ResetPosition();

        void TurnAnglesLeft(int amount, int speed);

        inline int GetPositionDiff(){return leftMotor.get_position_angle() - rightMotor.get_position_angle();} // might have to * -1
        inline int GetSpeedDiff(){return leftMotor.get_speed() - rightMotor.get_speed();}

        inline void waitUntilNotMoving()
        {
            leftMotor.wait_until_not_moving();
            rightMotor.wait_until_not_moving();
        }
        inline void waitUntilNotMoving2()
        {
            leftMotor.wait_until_not_moving2();
            rightMotor.wait_until_not_moving2();
        }

    protected:
        void SetSpeedSp(const int left_speed, const int right_speed);

};
class UtilityMotors
{
    public:
        MediumMotor lifterMotor;
        MediumMotor grabberMotor;

        UtilityMotors(const string& grabber_port, const string& lifter_port);

        void lift(const int position, const bool wait = true, const int speed_sp = 1000);
        void grab(const int speed_sp = 800, const int hold_speed = 400);
        void release(const int position, const int speed_sp = 800, const bool wait = true);

    protected:
        void reset();
    private:
        void grabber_move(const int position, const int speed_sp, const bool wait);
};
class Sensors
{
    public:
        ColorSensor leftColorSensor;
        ColorSensor rightColorSensor;
        GyroSensor gyroSensor;

        Sensors(const string& left_color_sensor_port, const string& right_color_sensor_port, const string& gyro_sensor_port);
};

class Debugger
{
    public:
        Debugger();
        Debugger(const string& file_name);
        ~Debugger();
        void DebugText(const string& text) const;
        void CacheText(const string& text);
        string DebugCachedText();
        
        inline void DisplayText(const char* text) 
        {
            _lcd.display_text(10, 10, text);
        }
        inline void DisplayText(const string& text)
        {
            DisplayText(text.c_str());
        }
        inline void ButtonPressDisplayText(const string& text)
        {
            DisplayText(text);
            Button::ButtonPress();
        }

        static void EnsureDir(const string& dir_name);
        static void EnsureDir(const char* dir_name);
    private:
        string log_file_name; 
        string _cache;

        static constexpr const char* LOG_DIR = "./log";
        static constexpr const int MAX_CACHE_SIZE = 4000;
        
        void ensure_log_dir();
        static bool directory_exists(const char* path);
        static bool directory_exists(const string& path);
        string get_log_file_name() const;
        void open_file();

        mutable ofstream out_file;

        Lcd _lcd;

};

class Robot : public MoveMotors, public UtilityMotors, public Sensors, public Debugger
{
    public:
        Stopwatch sw;

        Robot
        (
            const string& left_motor_port, const string& right_motor_port,
            const string& grabber_port, const string& lifter_port, 
            const string& left_color_sensor_port,const string& right_color_sensor_port, const string& gyro_sensor_port
        );
    
    private:

        static constexpr const double MIN_VOLTAGE = 7.7;

        void battery_check();
};

}

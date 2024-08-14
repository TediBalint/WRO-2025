#pragma once

#include "ev3fast.h"
#include <string>
#include <fstream>
#include <thread>
#include <functional>
#include <sstream>
#include <memory>
#include <unordered_map>

using namespace ev3fast;
using namespace std;

namespace robot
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
        
        void SetRamp(const int ramp_up, const int ramp_down);
        void ResetPosition();
        
        void SetPositionAngle(const int left_position_angle, const int right_position_angle);
        void SetPositionCm(const int left_position_cm, const int right_position_cm);

        void TurnAnglesLeft(int amount, int speed);

        inline int GetPositionSumAngle(){return leftMotor.get_position_angle() + rightMotor.get_position_angle();}
        inline double GetPositionSumCm(){return leftMotor.get_position_cm() + rightMotor.get_position_cm();}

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

        void lift(const int position, const bool wait = true, const int speed_sp = 800);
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
        Debugger(const string& log_dir_path, const string &file_name);
        virtual ~Debugger();
        void DebugText(const string& text);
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

    protected:
        string _log_dir_path;

    private:
        string _log_file_path; 
        
        string _cache;

        static constexpr const char* LOG_DIR = "./log";
        static constexpr const char* LOG_FILE_NAME = "/log.txt";
        static constexpr const int MAX_CACHE_SIZE = 4000;
        
        // ensures that the ./log directory exits.
        // DO NOT get this confused with the string get_log_dir_path returns!
        // get_log_dir_path returns the path to the log directory of the CURRENT run (these log directories are stored in ./log)
        void ensure_log_dir();

        static bool directory_exists(const char* path);
        static bool directory_exists(const string& path);
        string get_log_dir_path() const;
        void open_file();

        mutable ofstream out_file;

        Lcd _lcd;

};


class FunctionHolder 
{
    public:
        FunctionHolder(const function<double(double)>& f,const function<double(double)>& inv);
        virtual ~FunctionHolder() = default;
        virtual inline double Func(double x) const
        {
            return _func(x);
        }
        inline double Inverse(double x) const
        {
            return _inverse(x);
        }

    protected:
        const std::function<double(double)> _func;
    private:
        const std::function<double(double)> _inverse;
};

class LinearFunction : public FunctionHolder
{
    public:
        LinearFunction(const double m, const double b);
};

class CachedFunction : public FunctionHolder
{
    public:
        CachedFunction(const int cache_size, const function<double(double)>& f,const std::function<double(double)>& inv);

        virtual inline double Func(double x) const override
        {
            if(x >= 0)
            {
                return _func_cache[static_cast<int>(x)].first;
            }
            else
            {
                return _func_cache[static_cast<int>(-x)].second;
            }
        }

        static const CachedFunction SIN;
        static const CachedFunction COS; 
        static const CachedFunction SQUARE;

    private:
        vector<pair<double, double>> _func_cache;
        void cache_func(const int cache_size);
        
};

class RobotFunction
{
    public:
        virtual void Execute() = 0;
        RobotFunction(const string& func_string);
        RobotFunction(const string& func, const vector<int>& params);
        string To_String();

    protected:
        string _func;
        vector<int> _params;
    private:
        void Parse(const string& func_string);
};
class TurnFunc : public RobotFunction
{
    public:
        TurnFunc(const string& func_string);
        void Execute() override;
};
class ForwardCmGyroFunc : public RobotFunction
{
    public:
        ForwardCmGyroFunc(const string& func_string);
        void Execute() override;
};
class RobotFunctionFactory 
{

    public:
        static void RegisterFuncs();
        static unique_ptr<RobotFunction> Create(const string& func_string);

    private:
        static unordered_map<string, function<unique_ptr<RobotFunction>(const string&)>>& GetRegistry();
        static void Register(const string& name, function<unique_ptr<RobotFunction>(const string&)> creator);
};
class RobotProgram
{
    public:
        void Execute();
        RobotProgram(const string& path);
    
    private:
        string _path;
        vector<unique_ptr<RobotFunction>> _robot_funcs;
        void Parse();
};

class Robot : public MoveMotors, public UtilityMotors, public Sensors, public Debugger
{
    public:
        static constexpr int SPEED_CACHE_SIZE = 10000;
        Stopwatch sw;

        Robot
        (
            const string& left_motor_port, const string& right_motor_port,
            const string& grabber_port, const string& lifter_port, 
            const string& left_color_sensor_port,const string& right_color_sensor_port, const string& gyro_sensor_port
        );
        Robot
        (
            const string& left_motor_port, const string& right_motor_port,
            const string& grabber_port, const string& lifter_port, 
            const string& gyro_sensor_port
        );

        ~Robot() override;
        void PrintMotorInfo();

        inline void TurnLeft(const int speed, const int degrees, const double error_margin = 1.0, const bool stop = true, const bool debug = false)
        {
            turn_degrees(speed, -degrees, error_margin, stop, debug);
            stringstream ss;
            ss << "TurnLeft(" << speed << ", " << degrees << ", " << error_margin << ", " << static_cast<int>(stop) << ", " << static_cast<int>(debug) << ")\n";
            _func_debugger.DebugText(ss.str());
        }
        inline void TurnRight(const int speed, const int degrees, const double error_margin = 1.0, const bool stop = true, const bool debug = false)
        {
            turn_degrees(speed, degrees, error_margin, stop, debug);
            stringstream ss;
            ss << "TurnRight(" << speed << ", " << degrees << ", " << error_margin << ", " << static_cast<int>(stop) << ", " << static_cast<int>(debug) << ")\n";
            _func_debugger.DebugText(ss.str());
        }
        inline void TurnLeftOneWheel(const int speed, const int degrees, const double error_margin = 1.0, const bool stop = true, const bool debug = false)
        {
            turn_degrees_one_wheel(rightMotor, 1 ,speed, degrees, error_margin, stop, debug);
            stringstream ss;
            ss << "TurnLeftOneWheel(" << speed << ", " << degrees << ", " << error_margin << ", " << static_cast<int>(stop) << ", " << static_cast<int>(debug) << ")\n";
            _func_debugger.DebugText(ss.str());
        }
        inline void TurnRightOneWheel(const int speed, const int degrees, const double error_margin = 1.0, const bool stop = true, const bool debug = false)
        {
            turn_degrees_one_wheel(leftMotor, -1 ,speed, degrees, error_margin, stop, debug);
            stringstream ss;
            ss << "TurnRightOneWheel(" << speed << ", " << degrees << ", " << error_margin << ", " << static_cast<int>(stop) << ", " << static_cast<int>(debug) << ")\n";
            _func_debugger.DebugText(ss.str());
        }

    
    private:
        bool _is_runnig = true;
        thread _robot_thread;
        Debugger _func_debugger;

        void turn_degrees(int speed, const int degrees, const double error_margin, const bool stop, const bool debug);
        void turn_degrees_one_wheel(MediumMotor& motor, const int sign, int speed, int degrees, const double error_margin, const bool stop, const bool debug);

        template <typename Func, typename... Args>
        inline void forward_gyro_while_cond(Func cond_func, int speed, const double target_angle, const bool stop, const bool debug, Args... args)
        {
            speed *= 10;
            ResetPosition();
            const int sign = abs(speed)/speed;
 
        }

        void Acceleration(const int start_speed, const int max_speed, const double distance_cm);
        void Acceleration2(const int start_speed, const int max_speed, const double distance_cm);
        void Acceleration3(const int start_speed, const int max_speed, const double target_angle, const double distance_cm);

        void Deceleration(int max_speed, const double full_distance_cm, const double target_angle, const int sign);

        // run in different thread
        void predict_gyro();

        
};



}

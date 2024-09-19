#pragma once

#include "ev3fast.h"
#include <string>
#include <fstream>
#include <thread>
#include <functional>
#include <sstream>
#include <memory>
#include <unordered_map>
#include "movements.h"

using namespace ev3fast;
using namespace std;

namespace robot
{


class MoveMotors
{
    public:
        static constexpr int SPEED_CACHE_SIZE = 10000;

        MediumMotor leftMotor;
        MediumMotor rightMotor;

        MoveMotors(const string& left_motor_port, const string& right_motor_port);
        void RunBothMotors(const int left_speed, const int right_speed);
        void RunBothMotors(pair<int, int> speeds);
        void WaitUntilAbsSpeed(const int speed, const int offset = 5) const;
        
        void SetStopAction(const char* stop_action); 
        void StopBothMotors();
        void StopBothMotors(const char* stop_action);
        
        void SetRamp(const int left_ramp_up, const int right_ramp_up, const int left_ramp_down, const int right_ramp_down);
        void SetRamp(const int ramp_up, const int ramp_down);
        void ResetPosition();
        
        void SetPositionAngle(const int left_position_angle, const int right_position_angle);
        void SetPositionCm(const int left_position_cm, const int right_position_cm);

        void TurnAnglesLeft(int amount, int speed);

        inline int GetPositionSumAngle(){return leftMotor.get_position_angle() + rightMotor.get_position_angle();}
        inline double GetPositionSumCm(){return leftMotor.get_position_cm() + rightMotor.get_position_cm();}
        inline double GetAbsPositionSumCm(){return std::abs(leftMotor.get_position_cm()) + std::abs(rightMotor.get_position_cm());}

        inline int GetPositionDiffAngleAbs() {return std::abs(leftMotor.get_position_angle()) - std::abs(rightMotor.get_position_angle());}
        inline int GetPositionDiffAngle(){return leftMotor.get_position_angle() - rightMotor.get_position_angle();} // might have to * -1
        inline int GetPositionAvgAngle(){return (leftMotor.get_position_angle() + rightMotor.get_position_angle()) / 2;}
        inline double GetPositionAvgCm(){return (leftMotor.get_position_cm() + rightMotor.get_position_cm()) / 2;}

        inline int GetSpeedDiff(){return leftMotor.get_speed() - rightMotor.get_speed();} 
        inline int GetSpeedAvg(){return (leftMotor.get_speed() + rightMotor.get_speed()) / 2;}
        inline int GetSpeedAbsAvg(){return (std::abs(leftMotor.get_speed()) + std::abs(rightMotor.get_speed())) / 2;}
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
        void PrintMotorSpeedInfo();
        void PrintMotorPositionInfo();
        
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

class RobotData
{
    public:
        RobotData(const int angle, const int left_motor_angle, const int right_motor_angle);
        RobotData(Robot& robot);
        void SetData(Robot& robot);

        inline int GetAngle() const {return _angle;}
        inline int GetLeftMotorPositionAngle() const {return _left_position;}
        inline int GetRightMotorPoisitonAngle() const {return _right_position;}

        void Print();
        void Print(const string& s);
        void Debug(Debugger& debugger);
        void Debug(Debugger& debugger, const string& s);

        string GetDefaultString() const;
        string GetForwardData() const;

    private:
        int _angle;
        int _left_position;
        int _right_position;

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
        // right is positive, left is negative

        inline void TurnLeft(int speed, const int degrees, const bool stop = true) {_turn_handler->TurnLeft(speed, degrees, stop);}
        inline void TurnRight(int speed, const int degrees, const bool stop = true){_turn_handler->TurnRight(speed, degrees, stop);}
        inline void TurnToAngle(const int speed, const int target_angle, const bool stop = true){_turn_handler->TurnToAngle(speed, target_angle, stop);}
        inline void TurnToNextAngleLeft(const int speed, const int angle, const bool stop = true){_turn_handler->TurnToNextAngleLeft(speed, angle, stop);}
        inline void TurnToNextAngleRight(const int speed, const int angle, const bool stop = true){_turn_handler->TurnToNextAngleRight(speed, angle, stop);}
        
        inline void TurnLeftOneWheel(const int speed, const int degrees, const bool stop = true){_turn_one_wheel_hander->TurnLeftOneWheel(speed, degrees, stop);}
        inline void TurnRightOneWheel(const int speed, const int degrees, const bool stop = true){ _turn_one_wheel_hander->TurnRightOneWheel(speed, degrees, stop);}

        inline void TurnToAngleWithRightWheel(const int speed, const int angle, const bool stop = true){_turn_one_wheel_hander->TurnToAngleWithRightWheel(speed, angle, stop);}
        inline void TurnToAngleWithLeftWheel(const int speed, const int angle, const bool stop = true){_turn_one_wheel_hander->TurnToAngleWithLeftWheel(speed, angle, stop);}

        inline void TurnToNextLeftAngleWithLeftWheel(const int speed, const int round_angle, const bool stop = true){_turn_one_wheel_hander->TurnToNextLeftAngleWithLeftWheel(speed, round_angle, stop);}
        inline void TurnToNextRightAngleWithLeftWheel(const int speed, const int round_angle, const bool stop = true){_turn_one_wheel_hander->TurnToNextRightAngleWithLeftWheel(speed, round_angle, stop);}
        inline void TurnToNextLeftAngleWithRightWheel(const int speed, const int round_angle, const bool stop = true){_turn_one_wheel_hander->TurnToNextLeftAngleWithRightWheel(speed, round_angle, stop);}
        inline void TurnToNextRightAngleWithRightWheel(const int speed, const int round_angle, const bool stop = true){_turn_one_wheel_hander->TurnToNextRightAngleWithRightWheel(speed, round_angle, stop);}

        inline void Acceleration(const int start_speed, const int max_speed, const double distance_cm, const int target_angle){_forward_handler->Acceleration(start_speed, max_speed, distance_cm, target_angle);}

        inline void ForwardMiddle(const int speed, const double distance_cm, const int target_angle){_forward_handler->ForwardMiddle(speed, distance_cm, target_angle);}

        inline void Deceleration(const int start_speed, const int min_speed, const double distance_cm, const int target_angle, const bool stop = true){_forward_handler->Deceleration(start_speed, min_speed, distance_cm, target_angle, stop);}

        inline void ForwardCmToAngle(const int speed, const double distance_cm, const int target_angle, const bool stop = true){_forward_handler->ForwardCmToAngle(speed, distance_cm, target_angle, stop);}

        inline void ForwardCm(const int speed, const double distance_cm, const bool stop = true){ForwardCmToAngle(speed, distance_cm, gyroSensor.get_angle(), stop);}

        inline void ForwardCmRoundAngle(const int speed, const double distance_cm, const bool stop = true, const int round_angle = 90)
        {ForwardCmToAngle(speed, distance_cm, gyroSensor.get_rounded_angle(round_angle), stop);}

        void ForwardSecs(const int speed, const double time, const bool calibrate = true);
        void GoUntilColor(const int speed, ColorSensor& color_sensor, const Color color, const bool stop = true);
        void calibrate_gyro_sign();

        template <typename Turn_Handler>
        void SetTurnHandler() 
        {
            static_assert(is_base_of<TurnHandler, Turn_Handler>::value, "SetTurnHandler called with wrong typename: must be derived from TurnHandler");
            _turn_handler = make_unique<Turn_Handler>(*this);
        }
        template <typename Turn_One_Wheel_Handler>
        void SetTurnOneWheelHandler()
        {
            static_assert(is_base_of<TurnOneWheelHandler, Turn_One_Wheel_Handler>::value, "SetTurnOneWheelHandler called with wrong typename: must be derived from TurnOneWheelHandler");
            _turn_one_wheel_hander = make_unique<Turn_One_Wheel_Handler>(*this);
        }
        template <typename Forward_Handler>
        void SetForwardHandler()
        {
            static_assert(is_base_of<ForwardHandler, Forward_Handler>::value, "SetForwardHandler called with wrong typename: must be derived from ForwardHandler");
            _forward_handler = make_unique<Forward_Handler>(*this);
        }

    private:
        Debugger _func_debugger;

        void starting();

        unique_ptr<TurnHandler> _turn_handler;
        unique_ptr<TurnOneWheelHandler> _turn_one_wheel_hander;
        unique_ptr<ForwardHandler> _forward_handler;          
};



}

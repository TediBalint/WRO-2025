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
class Debugger
{
    public:
        Debugger();
        Debugger(const string& file_name);
        ~Debugger();
        void DebugText(const string& text) const;
        void CacheText(const string& text);
        string DebugCachedText();
        static void EnsureDir(const string& dir_name);
        static void EnsureDir(const char* dir_name);

        void DisplayText(const char* text);

    private:
        string log_file_name; 

        static constexpr const char* LOG_DIR = "./log";
        static constexpr const int MAX_CACHE_SIZE = 4000;
        string _cache;

        void ensure_log_dir();
        static bool directory_exists(const char* path);
        static bool directory_exists(const string& path);
        string get_log_file_name() const;
        void open_file();

        mutable ofstream out_file;

        Lcd _lcd;

};
// class Robot : public MoveMotors
// {
//     public:
//         MediumMotor lifterMotor;
//         MediumMotor grabberMotor;

//         GyroSensor gyroSensor;
//         ColorSensor leftColorSensor;
//         ColorSensor rightColorSensor;

//         Robot(string lifterMotorPort, string grabberMotorPort, string gyroPort, string leftColorSensorPort, string rightColorSensor);
//         Robot(string gyroPort);
        

//     private:
//         void runBothMotors(int leftSpeed, int rightSpeed);
//         void setMotorSpeed(int leftSpeed, int rightSpeed);
//         void stop(string stop_action);
// };

}

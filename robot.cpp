#include "robot.h"
#include "ev3fast.h"
#include <iostream>
#include <fstream>
#include <vector>
#include <dirent.h>
#include <string>
#include <algorithm>
#include <sys/stat.h>
#include <cstring>



namespace Robot
{
    using namespace ev3fast;
    using namespace std;

#pragma region MoveMotors
    MoveMotors::MoveMotors(const string& left_motor_port, const string& right_motor_port)
    : leftMotor(left_motor_port), rightMotor(right_motor_port)
    {
        
        rightMotor.set_polarity(MediumMotor::POLARITY_INVERSED);
        SetRamp(500, 100);
        ResetPosition();
    }
    void MoveMotors::RunBothMotors(const int left_speed, const int right_Speed)
    {
        SetSpeedSp(left_speed, right_Speed);
        leftMotor.run_forever();
        rightMotor.run_forever();
    }
    void MoveMotors::SleepUntilAbsSpeed(const int speed, const int offset) const
    {
        while (abs(leftMotor.get_speed()) < abs(speed) - offset || abs(rightMotor.get_speed()) < abs(speed) - offset)
        {
        }
    }
    void MoveMotors::SetStopAction(const char *stop_action)
    {
        leftMotor.set_stop_action(stop_action);
        rightMotor.set_stop_action(stop_action);
    }
    void MoveMotors::StopBothMotors()
    {
        leftMotor.stop();
        rightMotor.stop();
    }
    void MoveMotors::StopBothMotors(const char* stop_action)
    {
        leftMotor.stop(stop_action);
        rightMotor.stop(stop_action);
    }
    void MoveMotors::SetRamp(int ramp_up, int ramp_down)
    {
        leftMotor.set_ramp_up_sp(ramp_up);
        rightMotor.set_ramp_up_sp(ramp_up);
        leftMotor.set_ramp_down_sp(ramp_down);
        rightMotor.set_ramp_down_sp(ramp_down);
    }
    void MoveMotors::ResetPosition()
    {
        leftMotor.reset_position();
        rightMotor.reset_position();
    }
    void MoveMotors::TurnAnglesLeft(int amount, int speed)
    {
        SetStopAction(MediumMotor::STOP_ACTION_HOLD);
        RunBothMotors(-1 * speed, speed);
        while (abs(GetPositionDiff()) < amount)
        {
        }
        StopBothMotors();
        
    }
    void MoveMotors::SetSpeedSp(const int left_speed, const int right_speed)
    {
        leftMotor.set_speed_sp(left_speed);
        rightMotor.set_speed_sp(right_speed);
    }
#pragma endregion
#pragma region Debugger

    Debugger::Debugger()
    {
        ensure_log_dir();
        log_file_name = get_log_file_name();
        fprintf(stderr, "%s\n", log_file_name.c_str());
        open_file();
        DebugText("Log Started\n");
    }
    Debugger::Debugger(const string &file_name) : log_file_name(file_name)
    {
        ensure_log_dir();
        open_file();
        DebugText("Log Started\n");
    }
    Debugger::~Debugger()
    {
        if(!_cache.empty())
        {
            DebugCachedText();
        }
        if (out_file.is_open())
        {
            out_file.close();
        }
    }
    void Debugger::DebugText(const string &text) const
    {
        if (out_file.is_open()) 
        {
            out_file << text;
        }
        else
        {
            fprintf(stderr, "File stream is not open for logging.\n");
        }
    }
    void Debugger::CacheText(const string &text)
    {
        _cache += text;
        if(text.length() > MAX_CACHE_SIZE)
        {
            DebugCachedText();
        }
    }
    string Debugger::DebugCachedText()
    {
        string tmp = _cache;
        DebugText(_cache);
        _cache = "";
        return tmp;
    }
    void Debugger::EnsureDir(const string &dir_name)
    {
        if (!directory_exists(dir_name)) 
        {
            mkdir(dir_name.c_str(), 0777);
        }
    }
    void Debugger::EnsureDir(const char *dir_name)
    {
        if (!directory_exists(dir_name)) 
        {
            mkdir(dir_name, 0777);
        }
    }
    void Debugger::DisplayText(const char *text)
    {
        _lcd.display_text(10, 50, text);
    }
    void Debugger::ensure_log_dir()
    {
        EnsureDir(LOG_DIR);
    }
    bool Debugger::directory_exists(const string &path)
    {
        struct stat info;
        if (stat(path.c_str(), &info) != 0) {
            return false;
        } else if (info.st_mode & S_IFDIR) {
            return true;
        }
        return false;
    }
    bool Debugger::directory_exists(const char* path)
    {
        struct stat info;
        if (stat(path, &info) != 0) {
            return false;
        } else if (info.st_mode & S_IFDIR) {
            return true;
        }
        return false;
    }
    string Debugger::get_log_file_name() const
    {
        vector<string> logFiles;
        DIR *dir;
        struct dirent *ent;
        if ((dir = opendir(LOG_DIR)) != nullptr) 
        {
            while ((ent = readdir(dir)) != nullptr) 
            {
                if (strncmp(ent->d_name, "log_", 4) == 0) 
                {
                    logFiles.push_back(ent->d_name);
                }
            }
            closedir(dir);
        } 
        else 
        {
            perror("Could not open directory");
            return "";
        }

        int i = 1;
        if (!logFiles.empty()) 
        {
            sort(logFiles.begin(), logFiles.end());
            string lastLogFile = logFiles.back();
            i = stoi(lastLogFile.substr(4, 3)) + 1;
        }
        string logFileName = string(LOG_DIR) + "/log_" + to_string(i).insert(0, 3 - to_string(i).length(), '0') + ".txt";

        return logFileName;
    }
    void Debugger::open_file()
    {
        out_file.open(log_file_name, ios::out | ios::trunc);
        if (!out_file) 
        {
            fprintf(stderr, "Error opening file for logging: %s\n", log_file_name.c_str());
        }
    }
#pragma endregion
#pragma region Robot
    // Robot::Robot(string leftMotorPort, string rightMotorPort, string lifterMotorPort, string grabberMotorPort, string gyroPort, string leftColorSensorPort, string rightColorSensorPort)
    // {
    //     leftMotor(leftMotorPort);
    //     rightMotor(rightMotorPort);
    //     lifterMotor(lifterMotorPort);
    //     grabberMotor(grabberMotorPort);
    //     gyroSensor(gyroPort);
    //     leftColorSensor(leftColorSensorPort);
    //     rightColorSensor(rightColorSensorPort);
    // }

    // Robot::Robot(string leftMotorPort, string rightMotorPort, string gyroPort)
    // {
    //     leftMotor(leftMotorPort);
    //     rightMotor(rightMotorPort);
    //     gyroSensor(gyroPort);
    // }
    // void Robot::setMotorSpeed(int leftSpeed, int rightSpeed)
    // {  
    //     leftMotor.set_speed_sp(leftSpeed);
    //     rightMotor.set_speed_sp(rightSpeed);
    // }
    #pragma endregion
   
}

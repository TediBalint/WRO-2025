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
#include <cmath>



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
#pragma region UtilityMotors

    UtilityMotors::UtilityMotors(const string& grabber_port, const string& lifter_port) 
    : grabberMotor(grabber_port), lifterMotor(lifter_port)
    {
        grabberMotor.set_polarity(MediumMotor::POLARITY_INVERSED).set_position_angle(0);
        lifterMotor.set_position_angle(0);
    }
    void UtilityMotors::lift(const int position_sp, const bool wait, const int speed_sp)
    {
        lifterMotor.run_to_abs_pos(-position_sp, speed_sp, MediumMotor::STOP_ACTION_HOLD);
        if(wait)
        {
            lifterMotor.wait_until_not_moving();
        }
    }
    void UtilityMotors::grab(const int speed_sp, const int hold_speed)
    {
        grabber_move(0, speed_sp, true);
        grabberMotor.run_forever(hold_speed);
    }
    void UtilityMotors::release(const int position_sp, const int speed_sp, const bool wait)
    {
        grabberMotor.stop();
        grabber_move(position_sp, speed_sp, wait);
    }
    void UtilityMotors::reset()
    {
        grabberMotor.run_timed(1500, 200);
        grabberMotor.wait_until_not_moving();
        lifterMotor.set_position_angle(0); // 14 volt ????
        grabberMotor.set_position_angle(0); // - 20 volt ????
        grabberMotor.stop(MediumMotor::STOP_ACTION_BRAKE);
        lifterMotor.stop(MediumMotor::STOP_ACTION_HOLD);
    }
    void UtilityMotors::grabber_move(const int position_sp, const int speed_sp, const bool wait)
    {
        grabberMotor.run_to_abs_pos(-position_sp, speed_sp, MediumMotor::STOP_ACTION_HOLD);
        if(wait)
        {
            grabberMotor.wait_until_not_moving();
        }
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
#pragma region Sensors
    Sensors::Sensors(const string &left_color_sensor_port, const string &right_color_sensor_port, const string &gyro_sensor_port) 
    : leftColorSensor(left_color_sensor_port), rightColorSensor(right_color_sensor_port), gyroSensor(gyro_sensor_port)
    {
    }
#pragma endregion
#pragma region FunctionHolder
    FunctionHolder::FunctionHolder(const function<double(double)>& f, const function<double(double)>& inv)
    : _func(f), _inverse(inv)
    {
    }

#pragma endregion
#pragma region CachedFunctionHolder
    CachedFunction::CachedFunction(const int cache_size, const function<double(double)>& f, const function<double(double)>& inv) : FunctionHolder(f, inv)
    {
        cache_func(cache_size);
    }

    void CachedFunction::cache_func(const int cache_size)
    {
        for (int i = 0; i < cache_size; i++)
        {
            _func_cache.emplace_back(_func(static_cast<double>(i)), _func(static_cast<double>(-i)));
        }
    }

    const CachedFunction CachedFunction::SIN(360, 
    [](double x) { return std::sin(x * M_PI / 180); }, 
    [](double y) { return std::asin(y) * 180 / M_PI; });

    const CachedFunction CachedFunction::COS(360, 
    [](double x) { return std::cos(x * M_PI / 180); }, 
    [](double y) { return std::acos(y) * 180 / M_PI; });

#pragma endregion
#pragma region Robot
    Robot::Robot
    (
        const string &left_motor_port, const string &right_motor_port,
        const string &grabber_port, const string &lifter_port,
        const string &left_color_sensor_port, const string &right_color_sensor_port, const string &gyro_sensor_port
    )
    : MoveMotors(left_motor_port, right_motor_port), UtilityMotors(grabber_port, lifter_port), 
    Sensors(left_color_sensor_port, right_color_sensor_port, gyro_sensor_port), Debugger()
    {
        DisplayText("The end of the STORM");
        battery_check();
        sw.reset();
        sw.start();
        reset();
    }
    void Robot::battery_check()
    {
        for (int i = 0; i < 3; i++)
        {
            if(PowerSupply::battery.get_measured_volts() < MIN_VOLTAGE)
            {
                Sound::speak("low vaultage");
            }
            else
            {
                break;
            }
        }

        
    }
#pragma endregion


}

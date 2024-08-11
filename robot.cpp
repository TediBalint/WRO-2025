#include "robot.h"
#include "ev3fast.h"
#include <iostream>
#include <fstream>
#include <vector>
#include <dirent.h>
#include <string>
#include <algorithm>
#include <sys/stat.h>
#include <sstream>
#include <cstring>
#include <cmath>
#include <thread>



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
    [](double x) { return sin(x * M_PI / 180); }, 
    [](double y) { return asin(y) * 180 / M_PI; });

    const CachedFunction CachedFunction::COS(360, 
    [](double x) { return cos(x * M_PI / 180); }, 
    [](double y) { return acos(y) * 180 / M_PI; });

#pragma endregion

#pragma region RobotFunction
    RobotFunction::RobotFunction(const string &func_string)
    {
        Parse(func_string);
    }
    void RobotFunction::Parse(const string &func_string)
    {
        size_t start_pos = func_string.find('(');
        size_t end_pos = func_string.find(')');
        
        _func = func_string.substr(0, start_pos);

        string params_str = func_string.substr(start_pos + 1, end_pos - start_pos - 1);

        params_str.erase(remove(params_str.begin(), params_str.end(), ' '), params_str.end());

        stringstream ss(params_str);
        string param;
        while (getline(ss, param, ',')) 
        {
            _params.push_back(stoi(param));
        }
    }
#pragma endregion
#pragma region TurnFunc
    TurnFunc::TurnFunc(const string &func_string) : RobotFunction(func_string)
    {
    }
    void TurnFunc::Execute()
    {
    }
#pragma endregion
#pragma region ForwardCmGyroFunc
    ForwardCmGyroFunc::ForwardCmGyroFunc(const string &func_string) : RobotFunction(func_string)
    {
    }
    void ForwardCmGyroFunc::Execute()
    {
    }
#pragma endregion
#pragma region RobotFunctionFactory

    void RobotFunctionFactory::RegisterFuncs()
    {
        RobotFunctionFactory::Register("TurnLeft", [](const string& func_string) -> unique_ptr<RobotFunction> 
        {
            return make_unique<TurnFunc>(func_string);
        });
        RobotFunctionFactory::Register("TurnRight", [](const string& func_string) -> unique_ptr<RobotFunction> 
        {
            return make_unique<TurnFunc>(func_string);
        });
        RobotFunctionFactory::Register("TurnLeftOneWheel", [](const string& func_string) -> unique_ptr<RobotFunction> 
        {
            return make_unique<TurnFunc>(func_string);
        });
        RobotFunctionFactory::Register("TurnRightOneWheel", [](const string& func_string) -> unique_ptr<RobotFunction> 
        {
            return make_unique<TurnFunc>(func_string);
        });
        RobotFunctionFactory::Register("ForwardCm", [](const string& func_string) -> unique_ptr<RobotFunction> 
        {
            return make_unique<ForwardCmGyroFunc>(func_string);
        });
        RobotFunctionFactory::Register("ForwardCmSnap", [](const string& func_string) -> unique_ptr<RobotFunction> 
        {
            return make_unique<ForwardCmGyroFunc>(func_string);
        });
    }

    unique_ptr<RobotFunction> RobotFunctionFactory::Create(const string &func_string)
    {
        size_t pos = func_string.find('(');
        if (pos == string::npos) 
        {
            throw invalid_argument("In robot.cpp/RobotFunctionFactory RegisterFuncs, some func name is wrong (probably forgot to change it)\n");
        }
        string name = func_string.substr(0, pos);

        auto it = GetRegistry().find(name);
        if (it != GetRegistry().end()) {
            return (it->second)(func_string);
        }
        return nullptr;
    }

    unordered_map<string, function<unique_ptr<RobotFunction>(const string&)>>& RobotFunctionFactory::GetRegistry() 
    {
        static unordered_map<string, function<unique_ptr<RobotFunction>(const string&)>> registry;
        return registry;
    }
    void RobotFunctionFactory::Register(const string& name, function<unique_ptr<RobotFunction>(const string&)> creator) 
    {
        GetRegistry()[name] = creator;
    }
    
#pragma endregion
#pragma region RobotProgram
    void RobotProgram::Execute()
    {
        for (const auto& robo_func: _robot_funcs)
        {
            robo_func->Execute();
        }
        
    }
    RobotProgram::RobotProgram(const string &path)
    : _path(path)
    {
    }
    void RobotProgram::Parse()
    {
        ifstream _stream(_path);
        string line;
        while (getline(_stream, line))
        {
            _robot_funcs.push_back(RobotFunctionFactory::Create(line));
        }
    }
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
        PowerSupply::battery.battery_check();
        sw.reset();
        sw.start();

        _robot_thread = thread(&Robot::predict_gyro, this);
        
        reset();
    }

    Robot::~Robot()
    {
        _is_runnig = false;
        if(_robot_thread.joinable())
        {
            _robot_thread.join();
        }
        else
        {
            fprintf(stderr, "RobotThread not joinable");
        }
    }

    void Robot::PrintMotorInfo()
    {
        fprintf(stderr, "leftSpeed: %d rightSpeed: %d leftSpeed_sp: %d rightSpeed_sp: %d\n", leftMotor.get_speed(), rightMotor.get_speed(), leftMotor.get_speed_sp(), rightMotor.get_speed_sp());
    }

    void Robot::turn_degrees(int speed, const int degrees, const double error_margin, const bool stop, const bool debug)
    {
        speed = abs(speed * 10);
        SetRamp(300, 100);
        SetStopAction(MediumMotor::STOP_ACTION_BRAKE);

        int curr_speed;

        const CachedFunction* FUNC_PTR = &CachedFunction::SIN;
        const int OFFSET = -5;
        const double min_speed = min(abs(speed), 210);

        int SLOWDEGREE;
        const double D = FUNC_PTR->Inverse(min_speed / speed) - error_margin;
        const int sign = -abs(degrees) / degrees;

        const int target_angle = gyroSensor.get_angle();
        
        if(stop)
        {
            SLOWDEGREE = 45; 
        } 
        else
        {
            SLOWDEGREE = -1;
        }

        while (true)
        {
            double diff = abs(target_angle - gyroSensor.get_angle());
            if(diff <= error_margin)
            {
                if(stop)
                {
                    StopBothMotors();
                }
                break;
            }
            else if(diff <= SLOWDEGREE)
            {
                
                curr_speed = static_cast<int>(max(min_speed, speed * FUNC_PTR->Func(diff + D + OFFSET)) * sign);
                RunBothMotors(curr_speed, -curr_speed);
                if(debug)
                {
                    PrintMotorInfo();   
                }
            }
        }
        // not sure
        // waitUntilNotMoving2();
        waitUntilNotMoving();
    }

    void Robot::turn_degrees_one_wheel(MediumMotor &motor, const int sign, int speed, int degrees, const double error_margin, const bool stop, const bool debug)
    {
        SetRamp(100, 100);
        SetStopAction(MediumMotor::STOP_ACTION_BRAKE);

        if(speed < 0 || degrees < 0)
        {
            speed = -abs(speed);
            degrees = -abs(degrees);
        }

        speed *= 12;
        const int speed_sign = speed / abs(speed);
        const int min_speed = speed_sign * min(abs(speed), 210);

        const CachedFunction* FUNC_PTR = &CachedFunction::SIN;
        const int slow_degree = 45;
        const int OFFSET = 5;

        const double D = FUNC_PTR->Inverse(min_speed / speed) - error_margin;
        
        const double target_angle = gyroSensor.get_angle() + degrees * sign;

        while (true)
        {
            double diff = abs(target_angle - gyroSensor.get_angle());
            if(diff <= error_margin)
            {
                if(stop)
                {
                    motor.stop();
                }
                break;
            }
            if(diff <= slow_degree)
            {
                motor.run_forever(static_cast<int>(FUNC_PTR->Func(diff + D + OFFSET) * speed));
            }
        }

        // dunno 
        // motor.wait_until_not_moving2();
        motor.wait_until_not_moving();
        
    }

    void Robot::predict_gyro()
    {
        double gyro_speed_offset = 0;

        int last_gyro_angle = gyroSensor.get_angle_raw();

        double last_tick_count = 20.0;
        double tick_count = 0.0;

        while (_is_runnig)
        {
            tick_count++;
            int gyro_angle_raw = gyroSensor.get_angle_raw();

            if(last_gyro_angle != gyro_angle_raw)
            {
                gyro_speed_offset = 0;
                last_tick_count = tick_count;
                tick_count = 0.0;
            }
            else
            {
                gyro_speed_offset = gyro_angle_raw + tick_count / last_tick_count * Cache::get_angle_speed_diff(GetSpeedDiff());
            }
            gyroSensor.set_speed_offset(gyro_speed_offset);
            last_gyro_angle = gyro_angle_raw;
        }
        
    }

#pragma endregion



}

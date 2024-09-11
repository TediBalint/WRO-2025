#include "robot.h"
#include "math.h"
#include <iostream>
#include <vector>
#include <dirent.h>
#include <algorithm>
#include <sys/stat.h>
#include <cstring>
#include <cmath>
#include <thread>
#include "motorcontrol.h"
#include <memory>

namespace robot
{
    using namespace ev3fast;
    using namespace std;
    using namespace math;
    using namespace motorcontrol;

#pragma region MoveMotors
    MoveMotors::MoveMotors(const string& left_motor_port, const string& right_motor_port)
    : leftMotor(left_motor_port), rightMotor(right_motor_port)
    {
        Cache::make_int_char_cache_table(SPEED_CACHE_SIZE);
        leftMotor.set_polarity(MediumMotor::POLARITY_INVERSED);
        SetRamp(500, 100);
        ResetPosition();
    }
    void MoveMotors::RunBothMotors(const int left_speed, const int right_Speed)
    {
        SetSpeedSp(left_speed, right_Speed);
        leftMotor.run_forever();
        rightMotor.run_forever();
    }
    void MoveMotors::RunBothMotors(pair<int, int> speeds)
    {
        SetSpeedSp(speeds.first, speeds.second);
        leftMotor.run_forever();
        rightMotor.run_forever();
    }
    void MoveMotors::WaitUntilAbsSpeed(const int speed, const int offset) const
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
        SetStopAction(stop_action);
        leftMotor.stop();
        rightMotor.stop();
    }
    void MoveMotors::SetRamp(const int left_ramp_up, const int right_ramp_up, const int left_ramp_down, const int right_ramp_down)
    {
        leftMotor.set_ramp_up_sp(left_ramp_up);
        leftMotor.set_ramp_down_sp(left_ramp_down);
        rightMotor.set_ramp_up_sp(right_ramp_up);
        rightMotor.set_ramp_down_sp(right_ramp_down);
    }
    void MoveMotors::SetRamp(const int ramp_up, const int ramp_down)
    {
        SetRamp(ramp_up, ramp_up, ramp_down, ramp_down);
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
        while (abs(GetPositionDiffAngle()) < amount)
        {
        }
        StopBothMotors();
        
    }
    void MoveMotors::SetPositionAngle(const int left_position, const int right_position)
    {
        leftMotor.set_position_angle(left_position);
        rightMotor.set_position_angle(right_position);
    }
    void MoveMotors::SetPositionCm(const int left_position_cm, const int right_position_cm)
    {
        leftMotor.set_position_cm(left_position_cm);
        rightMotor.set_position_cm(right_position_cm);
    }
    void MoveMotors::SetSpeedSp(const int left_speed, const int right_speed)
    {
        leftMotor.set_speed_sp(left_speed);
        rightMotor.set_speed_sp(right_speed);
    }
    void MoveMotors::PrintMotorSpeedInfo()
    {
        fprintf(stderr, "leftSpeed: %d rightSpeed: %d leftSpeed_sp: %d rightSpeed_sp: %d\n", leftMotor.get_speed(), rightMotor.get_speed(), leftMotor.get_speed_sp(), rightMotor.get_speed_sp());
    }
    void MoveMotors::PrintMotorPositionInfo()
    {
        fprintf(stderr, "leftPosAngle: %d rightPosAngle: %d leftPosCm: %f rightPosCm: %f\n", leftMotor.get_position_angle(), rightMotor.get_position_angle(), leftMotor.get_position_cm(), rightMotor.get_position_cm());
    }

    

#pragma endregion
#pragma region UtilityMotors

    UtilityMotors::UtilityMotors(const string& grabber_port, const string& lifter_port) 
    : grabberMotor(grabber_port), lifterMotor(lifter_port)
    {
        grabberMotor.set_polarity(MediumMotor::POLARITY_INVERSED).set_position_angle(0);
        // grabberMotor.set_position_angle(0);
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
        grabber_move(80, speed_sp, true);
        grabberMotor.run_forever(hold_speed);
        sleep(1);
    }
    void UtilityMotors::release(const int position_sp, const int speed_sp, const bool wait)
    {
        grabberMotor.stop();
        grabber_move(position_sp, speed_sp, wait);
    }
    void UtilityMotors::reset()
    {
        // grabberMotor.run_timed(1000, 300);
        // grabberMotor.wait_until_not_moving();
        // lifterMotor.run_timed(1000, 300);
        // lifterMotor.wait_until_not_moving();
        lifterMotor.set_position_angle(0); // 14 volt ????
        grabberMotor.set_position_angle(0); // - 20 volt ????
        grabberMotor.stop(MediumMotor::STOP_ACTION_COAST);
        lifterMotor.stop(MediumMotor::STOP_ACTION_COAST);
    }
    void UtilityMotors::grabber_move(const int position_sp, const int speed_sp, const bool wait)
    {
        grabberMotor.run_to_abs_pos(position_sp, speed_sp, MediumMotor::STOP_ACTION_HOLD);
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
        _log_dir_path = get_log_dir_path();
        _log_file_path = _log_dir_path + LOG_FILE_NAME;
        EnsureDir(_log_dir_path);
        open_file();
        DebugText("Log Started\n");
    }
    Debugger::Debugger(const string& log_dir_path, const string &file_name) 
    : _log_dir_path(log_dir_path), _log_file_path(log_dir_path + "/" + file_name)
    {
        ensure_log_dir();
        EnsureDir(_log_dir_path);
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
    void Debugger::DebugText(const string &text)
    {
        if (!out_file.is_open()) 
        {
            open_file();
        }
        out_file << text;

        out_file.close();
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
    string Debugger::get_log_dir_path() const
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
        string logDirName = string(LOG_DIR) + "/log_" + to_string(i).insert(0, 3 - to_string(i).length(), '0');

        return logDirName;
    }
    void Debugger::open_file()
    {
        out_file.open(_log_file_path, ios::out | ios::app);
        if (!out_file) 
        {
            fprintf(stderr, "Error opening file for logging: %s\n", _log_file_path.c_str());
        }
    }
#pragma endregion
#pragma region Sensors
    Sensors::Sensors(const string &left_color_sensor_port, const string &right_color_sensor_port, const string &gyro_sensor_port) 
    : leftColorSensor(left_color_sensor_port), rightColorSensor(right_color_sensor_port), gyroSensor(gyro_sensor_port)
    {
    }
#pragma endregion


#pragma region RobotFunction
    RobotFunction::RobotFunction(const string &func_string)
    {
        Parse(func_string);
    }
    RobotFunction::RobotFunction(const string &func, const vector<int> &params)
    : _func(func), _params(params)
    {
    }
    string RobotFunction::To_String()
    {
        return _func + "(" + join(_params, ",") + ")";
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
    Sensors(left_color_sensor_port, right_color_sensor_port, gyro_sensor_port), Debugger(),
    _func_debugger(_log_dir_path, "Program.txt")
    {        
       starting();
    }

    Robot::Robot
    (
        const string &left_motor_port, const string &right_motor_port,
        const string &grabber_port, const string &lifter_port,
        const string &gyro_sensor_port
    )
    : MoveMotors(left_motor_port, right_motor_port), UtilityMotors(grabber_port, lifter_port), 
    Sensors("", "", gyro_sensor_port), Debugger(),
    _func_debugger(_log_dir_path, "Program.txt")
    {        
        starting();
    }

    void Robot::starting()
    {
        DisplayText("The end of the STORM");
        PowerSupply::battery.battery_check();
        sw.reset();
        sw.start();

        SetForwardHandler<ForwardLinearControl>();
        SetTurnHandler<TurnLinear>();

        Led::set_all(0, 128);
        reset();
    }
    
    // run when you rebuilt the robot and the gyro points in a different direction
    void Robot::calibrate_gyro_sign()
    {
        Debugger::EnsureDir(Cache::CACHE_DIR_BASE);
        Sound::speak("GyroSignCalibration", true);

        leftMotor.run_forever(100);
        sleep(0.5);
        leftMotor.stop(MediumMotor::STOP_ACTION_BRAKE);
        leftMotor.wait_until_not_moving2();

        std::ofstream stream(Cache::CACHE_DIR_BASE + "/" + GyroSensor::GYRO_SIGN_FILE_NAME + ".txt");
        if(gyroSensor.get_angle_raw() > 0)
        {
            stream << "1\n";
            fprintf(stderr, "calibrated gyro: right is positive\n");
        }
        else if(gyroSensor.get_angle_raw() < 0)
        {   
            stream << "-1\n";
            fprintf(stderr, "calibrated gyro: left is positive\n");
        }
        else
        {
            fprintf(stderr, "gyro calibration failed: Gyro value is 0\n");
        }
        stream.close();

    }

#pragma region TurnOneWheel
    void Robot::turn_degrees_one_wheel(MediumMotor &motor, const int sign, int speed, int degrees, const bool stop)
    {
        const int SLOWDOWNDEGREE = min(static_cast<int>(abs(degrees) / 3.0 * 2.65) , 30); // lehet kisebb?
        const int MIN_SPEED = 55;
        const int ERROR_MARGIN = 1;

        motor.reset_position();
        motor.set_ramp_up_sp(100);
        motor.set_ramp_down_sp(100);
        motor.set_stop_action(MediumMotor::STOP_ACTION_COAST);

        int speed_sign = 1;
        if(speed < 0 || degrees < 0)
        {
            speed_sign = -1;
            degrees = abs(degrees);
            speed = abs(speed);
        }
        const int target_angle = gyroSensor.get_angle() + degrees * sign * speed_sign;
        if(!stop)
        {
            motor.run_forever(speed * speed_sign);
            while ((target_angle - gyroSensor.get_angle()) * sign * speed_sign > ERROR_MARGIN)
            {
            }
            return;
        }
        while ((target_angle - gyroSensor.get_angle()) * speed_sign * sign > SLOWDOWNDEGREE)
        {
            motor.run_forever(speed * speed_sign);
        }
        LinearFunction func = LinearFunction::From2PointsAbs(static_cast<double>(abs(target_angle - gyroSensor.get_angle())), 0.0,static_cast<double>(motor.get_speed()),static_cast<double>(MIN_SPEED));
        while (true)
        {
            const int gyro_diff = target_angle - gyroSensor.get_angle();
            if(gyro_diff * sign * speed_sign < ERROR_MARGIN)
            {
                motor.stop();
                break;
            }
            motor.run_forever(func.Func(static_cast<double>(abs(gyro_diff))) * speed_sign);
        }
        motor.wait_until_not_moving2();
        sleep(0.033);
    }
    #pragma endregion
    #pragma region Forward
    void Robot::ForwardSecs(const int speed, const double time, const bool calibrate)
    {
        leftMotor.run_timed(static_cast<int>(time * 1000), speed);
        rightMotor.run_timed(static_cast<int>(time * 1000), speed);
        waitUntilNotMoving();
        waitUntilNotMoving2();
        if(calibrate)
        {
            gyroSensor.calibrate_angle_and_rate();
        }
    }
        
    
    void Robot::GoUntilColor(const int speed, ColorSensor &color_sensor, const Color color, const bool stop)
    {
        ResetPosition();
        Stopwatch sw;
        const double MOTOR_KP = 1.7;
        SetStopAction(MediumMotor::STOP_ACTION_BRAKE);
        
        const int speed_sign = abs(speed) / speed;
        int i = 0;
        sw.start();
        RunBothMotors(speed, speed);
        while (!color_sensor.is_color(color))
        {
            const int motor_diff = static_cast<int>(GetPositionDiffAngleAbs() * MOTOR_KP);
            RunBothMotors((abs(speed) - motor_diff) * speed_sign, (abs(speed) + motor_diff) * speed_sign);
        }
        StopBothMotors();      
    }
    #pragma endregion
#pragma endregion

#pragma endregion

    

}

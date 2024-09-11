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
    _func_debugger(_log_dir_path, "Program.txt"), _turn_handler(make_unique<TurnLinearSlow>(*this))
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
    _func_debugger(_log_dir_path, "Program.txt"), _turn_handler(make_unique<TurnLinearSlow>(*this))
    {        
        starting();
    }

    void Robot::starting()
    {
        DisplayText("The end of the STORM");
        PowerSupply::battery.battery_check();
        sw.reset();
        sw.start();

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

#pragma region Turn
    void Robot::turn_degrees(int speed, const int degrees, const int sign)
    {
        const int SLOWDOWNDEGREE = min(static_cast<int>(abs(degrees) / 3 * 2.95), 55);
        const int MIN_SPEED = 50;
        const int ERROR_MARGIN = 1;
        const double MOTOR_KP = 1.4;
        
        const int target_angle = gyroSensor.get_angle() + degrees;

        fprintf(stderr, "turn target_angle: %d\n", target_angle);
        while ((target_angle - gyroSensor.get_angle()) * sign > SLOWDOWNDEGREE)
        {
            const int motor_diff = static_cast<int>(round(GetPositionDiffAngleAbs() * MOTOR_KP));
            RunBothMotors((speed + motor_diff) * sign, (speed - motor_diff) * -sign);
        }
        LinearFunction func = LinearFunction::From2PointsAbs(static_cast<double>(abs(target_angle - gyroSensor.get_angle())), 0.0, static_cast<double>(abs(GetSpeedAbsAvg())), static_cast<double>(MIN_SPEED));
        while (true)
        {
            const int gyro_diff = (target_angle - gyroSensor.get_angle()) * sign;
            if(gyro_diff < ERROR_MARGIN)
            {
                StopBothMotors();
                break;
            }
            const double curr_speed = func.Func(static_cast<double>(abs(gyro_diff)));
            const double motor_diff = GetPositionDiffAngleAbs() * MOTOR_KP;
            RunBothMotors(static_cast<int>(curr_speed - motor_diff) * sign, static_cast<int>(curr_speed + motor_diff) * -sign);
        }
        waitUntilNotMoving2();
        fprintf(stderr, "turn end_angle: %d\n", gyroSensor.get_angle());

        // sleep(0.033);
    }
    void Robot::turn_degrees2(int speed, const int degrees, const int sign)
    {
        const int ERROR_MARGIN = 1;
        const double MOTOR_KP = 1.4;

        const int target_angle = gyroSensor.get_angle() + degrees;

        PIDController pid(30.0, 1, 0.1, target_angle);
        while (true)
        {
            const int gyro_diff = (target_angle - gyroSensor.get_angle()) * sign;
            if(gyro_diff < ERROR_MARGIN)
            {
                StopBothMotors();
                break;
            }
            const double curr_speed = min(1000.0, abs(pid.GetCorrection(gyro_diff)));
            const double motor_pos_diff = MOTOR_KP * GetPositionDiffAngle() * sign;
            RunBothMotors(static_cast<int>(curr_speed - motor_pos_diff) * sign, static_cast<int>(curr_speed + motor_pos_diff) * -sign);

        }
        waitUntilNotMoving2();
    }
    void Robot::turn_degrees2(int speed, const int degrees, const bool stop)
    {
        const int ERROR_MARGIN = 1;
        
        ResetPosition();
        SetRamp(100,100);
        SetStopAction(MediumMotor::STOP_ACTION_BRAKE);

        int sign = 1;
        if(speed < 0 || degrees < 0)
        {
            sign = -1;
            speed = abs(speed);
        }
        const int target_angle = gyroSensor.get_angle() + abs(degrees) * sign;

        PIDController pid(50.0, 5.0, 0.5, target_angle);
        while (true)
        {
            const int gyro_diff = target_angle - gyroSensor.get_angle();
            if(gyro_diff < ERROR_MARGIN)
            {
                StopBothMotors();
                break;
            }
            const int speed = static_cast<int>(pid.GetCorrection(static_cast<double>(gyro_diff))) * sign;
            fprintf(stderr, "diff: %d\tspeed: %d\n", gyro_diff, speed);

            RunBothMotors(-speed, speed);
        }
        waitUntilNotMoving2();
        

    }
    void Robot::turn_to_next_angle(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngle(speed, static_cast<int>(round(static_cast<double>(gyroSensor.get_angle() + round_angle) / round_angle) * round_angle), stop);
    }
    void Robot::turn_degrees_no_stop(int speed, const int target_angle, const int sign)
    {
        const double MOTOR_KP = 1.4;

        while ((target_angle - gyroSensor.get_angle()) * sign > 0)
        {
            const int motor_diff = static_cast<int>(round(GetPositionDiffAngleAbs() * MOTOR_KP));
            RunBothMotors((speed + motor_diff) * sign, (speed - motor_diff) * -sign);
        }
        return;
        
    }
#pragma endregion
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
    int Robot::prepare_turn(int &speed, const int degrees)
    {
        ResetPosition();
        SetRamp(100,100);
        SetStopAction(MediumMotor::STOP_ACTION_BRAKE);

        int sign = 1;
        if(speed < 0 || degrees < 0)
        {
            sign = -1;
            speed = abs(speed);
        }
        return sign;
    }
    int Robot::prepare_acceleration(int &start_speed, int &max_speed, double &distance_cm)
    {
        ResetPosition();
        SetRamp(300,150);
        int sign = 1;
        if(start_speed < 0 || max_speed < 0 || distance_cm < 0)
        {
            sign = -1;
        }
        start_speed = abs(start_speed);
        max_speed = abs(max_speed);
        distance_cm = abs(distance_cm);
        return sign;
    }
    #pragma region forward1
    void Robot::Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle)
    {
        // double Gyro_Kp = 10.0;
        const double MAX_ACCELERATION = 150.0;
        // const double MAX_ACCELERATION = 250.0;


        LinearFunction Gyro_Angle_Kp_Func(0.01, 0);
        LinearFunction Gyro_Rate_Kp_Func(0.003, 0.0);
        int sign = prepare_acceleration(start_speed, max_speed, distance_cm);
        const int gyro_start_diff = target_angle - gyroSensor.get_angle();
        LinearFunction speed_func = LinearFunction::From2PointsMaxSlope(0.0, distance_cm, static_cast<double>(start_speed), static_cast<double>(max_speed), MAX_ACCELERATION);
        
        while (abs(GetPositionSumCm()) / 2 < distance_cm)
        {
            const int abs_avg_speed = abs(GetSpeedAvg());
            const double avg_pos = (abs(rightMotor.get_position_cm()) + abs(leftMotor.get_position_cm())) / 2;
            const int gyro_diff = target_angle - gyroSensor.get_angle();
            int diff = 0;
            if(gyro_diff == 0)
            {   
                diff = (gyroSensor.get_rate() * Gyro_Rate_Kp_Func.Func(abs_avg_speed)) * sign;
            }
            else
            {
                diff = (gyro_diff * Gyro_Angle_Kp_Func.Func(abs_avg_speed)) * sign;
            }
            int left_speed, right_speed;
            if(diff < 5)
            {
                left_speed = min(max_speed, start_speed + static_cast<int>(speed_func.Func(abs(rightMotor.get_position_cm()))));
                right_speed = min(max_speed, start_speed + static_cast<int>(speed_func.Func(abs(leftMotor.get_position_cm()))));    
            }
            else
            {
                left_speed = min(max_speed, start_speed + static_cast<int>(speed_func.Func(abs(avg_pos))));
                right_speed = min(max_speed, start_speed + static_cast<int>(speed_func.Func(abs(avg_pos))));
            }
            
            RunBothMotors(sign * (left_speed + diff), sign * (right_speed - diff));
        }
    }
    void Robot::ForwardMiddle(int speed, double distance_cm, const int target_angle)
    {
        ResetPosition();
        int sign = 1;
        if(speed < 0 || distance_cm < 0)
        {
            sign = -1;
            speed = abs(speed);
            distance_cm = abs(distance_cm);
        }
        const double Gyro_Kp = 20.0;
        const double Motor_Kp = 0.7;
        
        while (abs(GetPositionSumCm()) / 2 < distance_cm)
        {
            const int diff = static_cast<int>(((target_angle - gyroSensor.get_angle()) * Gyro_Kp - GetPositionDiffAngle() * Motor_Kp) * sign);
            RunBothMotors(sign * (speed + diff), sign * (speed - diff));
        }
        
    }
    double Robot::Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop)
    {
        ResetPosition();
        // const double MAX_DECELERATION = 180.0;
        const double MAX_DECELERATION = 80.0; 
        const double STOP_CM = 0.2;
        
        LinearFunction Gyro_Angle_Kp_Func(0.005, 0.5);
        LinearFunction Gyro_Rate_Kp_Func(0.000, 0);

        const double distance_gone = GetPositionSumCm() / 2;
        SetStopAction(MediumMotor::STOP_ACTION_BRAKE);
        int sign = prepare_acceleration(min_speed, start_speed, distance_cm);
        
        LinearFunction speed_func = LinearFunction::From2PointsMaxSlope(0, distance_cm - STOP_CM, static_cast<double>(min_speed), static_cast<double>(start_speed), MAX_DECELERATION);

        double left_cm_left = 20.0;
        double right_cm_left = 20.0;
        
        while (left_cm_left > STOP_CM && right_cm_left > STOP_CM)
        {
            left_cm_left = leftMotor.get_cm_left(distance_cm);
            right_cm_left = rightMotor.get_cm_left(distance_cm);
            const double avg_cm_left = (left_cm_left + right_cm_left) / 2;

            const int abs_speed_avg = abs(GetSpeedAvg());
            const int gyro_diff = target_angle - gyroSensor.get_angle();
            const double gyro_correction = (gyro_diff * Gyro_Angle_Kp_Func.Func(abs_speed_avg) - gyroSensor.get_rate() * Gyro_Rate_Kp_Func.Func(abs_speed_avg)) * sign;

            int left_speed, right_speed;
           
            left_speed = max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left) + gyro_correction)) * sign;
            right_speed = max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left) - gyro_correction)) * sign;            
            
            RunBothMotors(left_speed, right_speed);
        }
        // PrintMotorSpeedInfo();
        if(stop)
        {   
            StopBothMotors();
            waitUntilNotMoving2();
        }
        
        return distance_gone + GetPositionSumCm() / 2;
    }
    void Robot::ForwardCmToAngle(const int speed, const double distance_cm, const int target_angle, const bool stop)
    {
        fprintf(stderr, "Forward target_angle: %d\n", target_angle);
        // ResetPosition();
        if(!stop)
        {
            const double acceleration_distance = min(8.0, abs(distance_cm)) * distance_cm / abs(distance_cm);
            Acceleration2(60, speed, acceleration_distance, target_angle);
            int sign = distance_cm/abs(distance_cm);
            ForwardMiddle(speed, (abs(distance_cm) - acceleration_distance) * sign, target_angle);
        }
        else if(abs(distance_cm) >= 24)
        {
            int sign = distance_cm/abs(distance_cm);
            Acceleration2(60, speed, 8 * sign, target_angle);
            ForwardMiddle(GetSpeedAvg(), (abs(distance_cm) - 24) * sign, target_angle);
            Deceleration(GetSpeedAvg(), 50, 16 * sign, target_angle);
        }
        else if(abs(distance_cm) < 24)
        {
            Acceleration2(60, speed, distance_cm / 3, target_angle);
            Deceleration(abs(GetSpeedAvg()), 50, distance_cm / 3 * 2, target_angle);
        }
        fprintf(stderr, "Forward end_angle: %d\n", gyroSensor.get_angle());
    }
    #pragma endregion
    #pragma region forward2
    void Robot::Acceleration2(int start_speed, int max_speed, double distance_cm, const int target_angle)
    {
        const double MAX_ACCELERATION = 150.0;
        int sign = prepare_acceleration(start_speed, max_speed, distance_cm);
        LinearFunction speed_func = LinearFunction::From2PointsMaxSlope(0.0, distance_cm, static_cast<double>(start_speed), static_cast<double>(max_speed), MAX_ACCELERATION);
        PIDController pid(1.5, 0.4, 0.04, target_angle);
        LinearFunction diff_func(1.0/1000.0, 0);

        // PIDController pid(10.0, 1.1, 0.02, target_angle);

        while (abs(GetPositionSumCm()) / 2 < distance_cm)
        {
            const double avg_pos = (abs(rightMotor.get_position_cm()) + abs(leftMotor.get_position_cm())) / 2;
            const int correction = static_cast<int>(min(1.0, diff_func.Func(static_cast<double>(GetSpeedAbsAvg()))) * pid.GetCorrection(static_cast<double>(GetPositionDiffAngle()))) * sign;
            const int speed = static_cast<int>(speed_func.Func(avg_pos));
            RunBothMotors(sign * (speed + correction), sign * (speed - correction));
        }
    }
    void Robot::Acceleration3(int start_speed, int max_speed, double distance_cm, const int target_angle)
    {
        
    }
    void Robot::ForwardMiddle2(int speed, double distance_cm, const int target_angle)
    {
        ResetPosition();
        int sign = prepare_acceleration(speed, *(new int(0)), distance_cm);
        PIDController pid(5.0, 0.1, 0.01, target_angle);
        // PIDController pid(1, 0.1, 0.01, target_angle);
        while (abs(GetPositionSumCm()) / 2 < distance_cm)
        {
            const int diff = static_cast<int>(pid.GetCorrection(gyroSensor.get_angle())) * sign;
            RunBothMotors(sign * (speed + diff), sign * (speed - diff));
        }
    }
    void Robot::Deceleration2(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop)
    {
        ResetPosition();
        SetStopAction(MediumMotor::STOP_ACTION_BRAKE);
        const double MAX_DECELERATION = 80.0;
        const double STOP_CM = 0.2;

        int sign = prepare_acceleration(min_speed, start_speed, distance_cm);

        LinearFunction speed_func = LinearFunction::From2PointsMaxSlope(0.0, distance_cm - STOP_CM, static_cast<double>(min_speed), static_cast<double>(start_speed), MAX_DECELERATION);
        // PIDController pid(1.0, 0.1, 0.01, target_angle);
        PIDController pid(5.0, 0.1, 0.01, target_angle);
        LinearFunction diff_func(1.0/1000.0, 0.1);

        double avg_cm_left = 20.0;

        while (avg_cm_left > STOP_CM)
        {
            avg_cm_left = abs(leftMotor.get_cm_left(distance_cm) + rightMotor.get_cm_left(distance_cm)) / 2;
            const int diff = static_cast<int>(min(1.0, diff_func.Func(GetSpeedAbsAvg())) * (pid.GetCorrection(static_cast<double>(gyroSensor.get_angle())))) * sign;
            const int speed = speed_func.Func(avg_cm_left);
            RunBothMotors(sign * (speed + diff), sign * (speed - diff));
        }
        if(stop)
        {
            StopBothMotors();
            waitUntilNotMoving2();
        }

        
        
    }

    

    void Robot::ForwardCmToAngle2(const int speed, const double distance_cm, const int target_angle, const bool stop)
    {
        fprintf(stderr, "Forward target_angle: %d\n", target_angle);
        // ResetPosition();
        if(!stop)
        {
            const double acceleration_distance = min(8.0, abs(distance_cm)) * distance_cm / abs(distance_cm);
            Acceleration2(80, speed, acceleration_distance, target_angle);
            int sign = distance_cm/abs(distance_cm);
            ForwardMiddle2(speed, (abs(distance_cm) - acceleration_distance) * sign, target_angle);
        }
        else if(abs(distance_cm) >= 24)
        {
            int sign = distance_cm/abs(distance_cm);
            Acceleration2(80, speed, 8 * sign, target_angle);
            ForwardMiddle2(GetSpeedAvg(), (abs(distance_cm) - 24) * sign, target_angle);
            Deceleration2(GetSpeedAvg(), 50, 16 * sign, target_angle);
        }
        else if(abs(distance_cm) < 24)
        {
            Acceleration2(80, speed, distance_cm / 3, target_angle);
            Deceleration2(abs(GetSpeedAvg()), 50, distance_cm / 3 * 2, target_angle);
        }
        fprintf(stderr, "Forward end_angle: %d\n", gyroSensor.get_angle());
    }
    #pragma endregion
    
    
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

    

}

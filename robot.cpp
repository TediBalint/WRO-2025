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
        SetTurnOneWheelHandler<TurnOneWheelLinear>();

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

#include "Robot.h"
#include <iostream>        
#include <cmath>           
#include <thread>          
#include <fstream>         
#include <unistd.h>       

#include "Movements/TurnTwoWheelHandlers/TurnTwoWheelLinear.h"
#include "Movements/TurnOneWheelHandlers/TurnOneWheelLinear.h"
#include "Movements/ForwardHandlers/ForwardLinearControl.h"
#include "EV3Fast/Devices/Led.h"
#include "EV3Fast/Devices/PowerSupply.h"
#include "EV3Fast/Cache.h"
#include "EV3Fast/Sound.h"
#include "EV3Fast/Stopwatch.h"

namespace robot
{
    Robot::Robot
    (
        const std::string &left_motor_port, const std::string &right_motor_port,
        const std::string &grabber_port, const std::string &lifter_port,
        const std::string &left_color_sensor_port, const std::string &right_color_sensor_port,
        const std::string &gyro_sensor_port, const std::string &rear_color_sensor_port
    )
    : MoveMotors(left_motor_port, right_motor_port), UtilityMotors(grabber_port, lifter_port),
    Sensors(left_color_sensor_port, right_color_sensor_port, gyro_sensor_port, rear_color_sensor_port), Debugger(),
    _func_debugger(_log_dir_path, "Program.txt")
    {
        starting();
    }

    Robot::Robot
    (
        const std::string &left_motor_port, const std::string &right_motor_port,
        const std::string &grabber_port, const std::string &lifter_port,
        const std::string &left_color_sensor_port, const std::string &right_color_sensor_port,
        const std::string &gyro_sensor_port
    )
    : MoveMotors(left_motor_port, right_motor_port), UtilityMotors(grabber_port, lifter_port), 
    Sensors(left_color_sensor_port, right_color_sensor_port, gyro_sensor_port, ""), Debugger(),
    _func_debugger(_log_dir_path, "Program.txt")
    {        
       starting();
    }

    Robot::Robot
    (
        const std::string &left_motor_port, const std::string &right_motor_port,
        const std::string &grabber_port, const std::string &lifter_port,
        const std::string &gyro_sensor_port
    )
    : MoveMotors(left_motor_port, right_motor_port), UtilityMotors(grabber_port, lifter_port), 
    Sensors("", "", gyro_sensor_port, ""), Debugger(),
    _func_debugger(_log_dir_path, "Program.txt")
    {        
        starting();
    }

    // Robot::Robot
    // (
    //     const std::string &left_motor_port, const std::string &right_motor_port, 
    //     const std::string &gyro_sensor_port
    // ) : MoveMotors(left_motor_port, right_motor_port),  Sensors("", "", gyro_sensor_port), Debugger(),
    // _func_debugger(_log_dir_path, "Program.txt")
    // {
    //     starting();
    // }

    void Robot::TurnLeft(int speed, const int degrees, const bool stop)
    {
        _turn_two_wheel_handler->TurnLeft(speed, degrees, stop);
    }

    void Robot::TurnRight(int speed, const int degrees, const bool stop)
    {
        _turn_two_wheel_handler->TurnRight(speed, degrees, stop);
    }

    void Robot::TurnToAngle(const int speed, const int target_angle, const bool stop)
    {
        _turn_two_wheel_handler->TurnToAngle(speed, target_angle, stop);
    }

    void Robot::TurnToNextAngleLeft(const int speed, const int angle, const bool stop)
    {
        _turn_two_wheel_handler->TurnToNextAngleLeft(speed, angle, stop);
    }

    void Robot::TurnToNextAngleRight(const int speed, const int angle, const bool stop)
    {
        _turn_two_wheel_handler->TurnToNextAngleRight(speed, angle, stop);
    }

    void Robot::TurnLeftOneWheel(const int speed, const int degrees, const bool stop)
    {
        _turn_one_wheel_hander->TurnLeftOneWheel(speed, degrees, stop);
    }

    void Robot::TurnRightOneWheel(const int speed, const int degrees, const bool stop)
    {
        _turn_one_wheel_hander->TurnRightOneWheel(speed, degrees, stop);
    }

    void Robot::TurnToAngleWithRightWheel(const int speed, const int angle, const bool stop)
    {
        _turn_one_wheel_hander->TurnToAngleWithRightWheel(speed, angle, stop);
    }

    void Robot::TurnToAngleWithLeftWheel(const int speed, const int angle, const bool stop)
    {
        _turn_one_wheel_hander->TurnToAngleWithLeftWheel(speed, angle, stop);
    }

    void Robot::TurnToNextLeftAngleWithLeftWheel(const int speed, const int round_angle, const bool stop)
    {
        _turn_one_wheel_hander->TurnToNextLeftAngleWithLeftWheel(speed, round_angle, stop);
    }

    void Robot::TurnToNextRightAngleWithLeftWheel(const int speed, const int round_angle, const bool stop)
    {
        _turn_one_wheel_hander->TurnToNextRightAngleWithLeftWheel(speed, round_angle, stop);
    }

    void Robot::TurnToNextLeftAngleWithRightWheel(const int speed, const int round_angle, const bool stop)
    {
        _turn_one_wheel_hander->TurnToNextLeftAngleWithRightWheel(speed, round_angle, stop);
    }

    void Robot::TurnToNextRightAngleWithRightWheel(const int speed, const int round_angle, const bool stop)
    {
        _turn_one_wheel_hander->TurnToNextRightAngleWithRightWheel(speed, round_angle, stop);
    }

    void Robot::Acceleration(const int start_speed, const int max_speed, const double distance_cm, const int target_angle)
    {
        _forward_handler->Acceleration(start_speed, max_speed, distance_cm, target_angle);
    }

    void Robot::ForwardMiddle(const int speed, const double distance_cm, const int target_angle)
    {
        _forward_handler->ForwardMiddle(speed, distance_cm, target_angle);
    }

    void Robot::Deceleration(const int start_speed, const int min_speed, const double distance_cm, const int target_angle, const bool stop)
    {
        _forward_handler->Deceleration(start_speed, min_speed, distance_cm, target_angle, stop);
    }

    void Robot::ForwardCmToAngle(const int speed, const double distance_cm, const int target_angle, const bool stop)
    {
        _forward_handler->ForwardCmToAngle(speed, distance_cm, target_angle, stop);
    }

    void Robot::ForwardCm(const int speed, const double distance_cm, const bool stop, const int offset)
    {
        ForwardCmToAngle(speed, distance_cm, gyroSensor.get_angle() + offset, stop);
    }

    void Robot::ForwardCmRoundAngle(const int speed, const double distance_cm, const bool stop, const int round_angle)
    {
        ForwardCmToAngle(speed, distance_cm, gyroSensor.get_rounded_angle(round_angle), stop);
    }

    void Robot::starting()
    {
        DisplayText("The end of the STORM");
        // ev3fast::PowerSupply::battery.battery_check();
        sw.reset();
        sw.start();

        SetForwardHandler<ForwardLinearControl>();
        SetTurnTwoWheelHandler<TurnTwoWheelLinear>();
        SetTurnOneWheelHandler<TurnOneWheelLinear>();

        ev3fast::Led::set_all(0, 128);
        // reset();
    }

    void Robot::ForwardUntilColorOrCm(const int speed, const double distance_cm, ev3fast::ColorSensor &color_sensor, const ev3fast::Color color, const bool stop)
    {
        ResetPosition();
        
        const double MOTOR_KP = 1.7;
        double distance = 0.0;
        SetStopAction(ev3fast::MediumMotor::STOP_ACTION_BRAKE);
        
        const int speed_sign = abs(speed) / speed;
        RunBothMotors(speed, speed);
        while (!color_sensor.is_color(color) && distance < distance_cm)
        {
            distance = GetAbsPositionSumCm(); 
            const int motor_diff = static_cast<int>(GetPositionDiffAngleAbs() * MOTOR_KP);
            RunBothMotors((abs(speed) - motor_diff) * speed_sign, (abs(speed) + motor_diff) * speed_sign);
        }
        if(stop)
        {
            StopBothMotors();   
            waitUntilNotMoving2();
        }
    }

    // run when you rebuilt the robot and the gyro points in a different direction
    void Robot::CalibrateGyroSign()
    {
        Debugger::EnsureDir(ev3fast::Cache::CACHE_DIR_BASE);
        // ev3fast::Sound::speak("Gyro    Calib", true);

        leftMotor.run_forever(200);
        sleep(1.5);
        leftMotor.stop(ev3fast::MediumMotor::STOP_ACTION_BRAKE);
        leftMotor.wait_until_not_moving2();

        std::ofstream stream(ev3fast::Cache::CACHE_DIR_BASE + "/" + ev3fast::GyroSensor::GYRO_SIGN_FILE_NAME + ".txt");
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
    void Robot::CalibrateColorSensors()
    {
        rightColorSensor.calibrate_colors();
        leftColorSensor.calibrate_colors();
        rearColorSensor.calibrate_colors();
        // rightColorSensor.calibrate_reflection();
        // leftColorSensor.calibrate_reflection();
    }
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
    void Robot::GoUntilColor(const int speed, ev3fast::ColorSensor &color_sensor, const ev3fast::Color color, const bool stop)
    {
        ResetPosition();
        
        // ev3fast::Stopwatch sw;  
        // stopwatch arra, hogy x optimalizaljuk, hogy mennyit megyunk siman, mikor lassulunk a vonal elott

        const double MOTOR_KP = 1.7;
        SetStopAction(ev3fast::MediumMotor::STOP_ACTION_BRAKE);
        
        const int speed_sign = abs(speed) / speed;
        int i = 0;
        // sw.start();
        RunBothMotors(speed, speed);
        while (!color_sensor.is_color(color))
        {
            const int motor_diff = static_cast<int>(GetPositionDiffAngleAbs() * MOTOR_KP);
            RunBothMotors((abs(speed) - motor_diff) * speed_sign, (abs(speed) + motor_diff) * speed_sign);
        }
        if(stop)
        {
            StopBothMotors();   
            waitUntilNotMoving2();
        }
    }

    void Robot::AlignOnColor(const int speed, const ev3fast::Color color, const bool stop)
    {
        ResetPosition();
        const double MOTOR_KP = 1.3;
        SetStopAction(ev3fast::MediumMotor::STOP_ACTION_HOLD);
        // stop action coast lehetne
        
        const int speed_sign = abs(speed) / speed;
        RunBothMotors(speed, speed);

        bool left_stopped = false;bool right_stopped = false;
        while (!(left_stopped && right_stopped))
        {
            if(leftColorSensor.is_color(color) && !left_stopped)
            {
                left_stopped = true;
                if(stop) leftMotor.stop();
            }
            if(rightColorSensor.is_color(color) && !right_stopped)
            {
                right_stopped = true;
                if(stop) rightMotor.stop();
            }
            const int motor_diff = static_cast<int>(GetPositionDiffAngleAbs() * MOTOR_KP);
            if(!left_stopped) leftMotor.run_forever((abs(speed) - motor_diff) * speed_sign);
            if(!right_stopped) rightMotor.run_forever((abs(speed) + motor_diff) * speed_sign);
        }
        if(stop)
        {
            RunBothMotors(0, 0);
            StopBothMotors(ev3fast::MediumMotor::STOP_ACTION_COAST);
            waitUntilNotMoving2();
        }
        // nem kell runbothmotors ha stop action coast lenne elobb
    }
}

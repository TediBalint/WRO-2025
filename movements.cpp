#include "movements.h"
#include "math.h"
#include <cmath>
#include "motorcontrol.h"
#include "robot.h"

namespace robot
{
    using namespace math;
    using namespace std;
    using namespace motorcontrol;

#pragma region Turn
#pragma region TurnHandler
    TurnHandler::TurnHandler(Robot &robot)
    : _robot(robot)
    {
    }
    void TurnHandler::TurnToAngle(int speed, int target_angle, bool stop)
    {
        turn_degrees(speed, target_angle - _robot.gyroSensor.get_angle(), stop);
    }
    void TurnHandler::turn_degrees(int speed, int degrees, const bool stop)
    {
        int sign = prepare(speed, degrees);
        if(!stop)
        {
            turn_degrees_stop_false(speed, degrees, sign);
            return;
        }
        turn_signed_degrees(speed, degrees, sign);
    }
    void TurnHandler::turn_degrees_stop_false(const int speed, const int degrees, const int sign)
    {
        const double MOTOR_KP = 1.4;
        const int target_angle = _robot.gyroSensor.get_angle() + degrees * sign;
        while ((target_angle - _robot.gyroSensor.get_angle()) * sign > 0)
        {
            const int motor_diff = static_cast<int>(round(_robot.GetPositionDiffAngleAbs() * MOTOR_KP));
            _robot.RunBothMotors((speed + motor_diff) * sign, (speed - motor_diff) * sign);
        }
    }
    void TurnHandler::turn_to_next_angle(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngle(speed, _robot.gyroSensor.get_next_angle(round_angle), stop);
    }
    int TurnHandler::get_target_angle(const int degrees, const int sign) const
    {
        return _robot.gyroSensor.get_angle() + degrees * sign;
    }
    int TurnHandler::get_gyro_diff(const int target_angle, const int sign) const
    {
        return (target_angle - _robot.gyroSensor.get_angle()) * sign;
    }
    int TurnHandler::prepare(int &speed, int &degrees)
    {
        _robot.ResetPosition();
        _robot.SetRamp(100, 100);
        _robot.SetStopAction(MediumMotor::STOP_ACTION_BRAKE);
        int sign = 1;
        if(speed < 0 || degrees < 0)
        {
            sign = -1;
            speed = abs(speed);
            degrees = abs(degrees);
        }
        return sign;
    }
#pragma endregion
#pragma region TurnLinearSlow
    TurnLinear::TurnLinear(Robot &robot)
    : TurnHandler(robot)
    {
    }
    void TurnLinear::turn_signed_degrees(const int speed, const int degrees, const int sign)
    {
        const int SLOWDOWNDEGREE = min(static_cast<int>(static_cast<double>(degrees) / 3.0 * 2.95), 55);
        const int MIN_SPEED = 50;
        const int ERROR_MARGIN = 1;
        const double MOTOR_KP = 1.4;

        const int target_angle = get_target_angle(degrees, sign);

        while (get_gyro_diff(target_angle, sign) > SLOWDOWNDEGREE)
        {
            const int motor_diff = static_cast<int>(round(_robot.GetPositionDiffAngleAbs() * MOTOR_KP));
            _robot.RunBothMotors((speed + motor_diff) * sign, (speed - motor_diff) * -sign);
        }
        LinearFunction func = LinearFunction::From2PointsAbs(static_cast<double>(abs(get_gyro_diff(target_angle, sign))), 0.0, static_cast<double>(_robot.GetSpeedAbsAvg()), static_cast<double>(MIN_SPEED));
        while (true)
        {
            const int gyro_diff = get_gyro_diff(target_angle, sign);
            if(gyro_diff < ERROR_MARGIN)
            {
                _robot.StopBothMotors();
                break;
            }
            const double curr_speed = func.Func(static_cast<double>(gyro_diff));
            const double motor_diff = _robot.GetPositionDiffAngleAbs() * MOTOR_KP;
            _robot.RunBothMotors(static_cast<int>(curr_speed - motor_diff) * sign, static_cast<int>(curr_speed + motor_diff) * -sign);
        }
        _robot.waitUntilNotMoving2();  
    }
#pragma endregion
#pragma region TurnPid
    TurnPid::TurnPid(Robot &robot)
    : TurnHandler(robot)
    {
    }
    void TurnPid::turn_signed_degrees(const int speed, const int degrees, const int sign)
    {
        const int ERROR_MARGIN = 1;
        const int target_angle = get_target_angle(degrees, sign);

        PIDController pid(50.0, 5.0, 0.5, target_angle);
        while (true)
        {
            const int gyro_diff = get_gyro_diff(target_angle, sign);
            if(gyro_diff < ERROR_MARGIN)
            {
                _robot.StopBothMotors();
                break;
            }
            const int speed = static_cast<int>(pid.GetCorrection(static_cast<double>(gyro_diff))) * sign;
            _robot.RunBothMotors(speed, -speed);
        }
        _robot.waitUntilNotMoving2();        
    }
#pragma endregion
#pragma endregion
#pragma region TurnOneWheel
#pragma region TurnOneWheelHandler

    TurnOneWheelHandler::TurnOneWheelHandler(Robot &robot)
    : _robot(robot)
    {
    }

    void TurnOneWheelHandler::TurnLeftOneWheel(const int speed, const int degrees, const bool stop)
    {
        turn_degrees_one_wheel(_robot.leftMotor, speed, degrees, stop, _LEFT_MOTOR_SIGN);
    }

    void TurnOneWheelHandler::TurnRightOneWheel(const int speed, const int degrees, const bool stop)
    {
        turn_degrees_one_wheel(_robot.rightMotor,  speed, degrees, stop, _RIGHT_MOTOR_SIGN);
    }

    void TurnOneWheelHandler::TurnToAngleWithRightWheel(const int speed, const int angle, const bool stop)
    {
        TurnLeftOneWheel(speed, -(angle - _robot.gyroSensor.get_angle()), stop);
    }

    void TurnOneWheelHandler::TurnToAngleWithLeftWheel(const int speed, const int angle, const bool stop)
    {
        TurnRightOneWheel(speed, -(angle - _robot.gyroSensor.get_angle()), stop);
    }

    void TurnOneWheelHandler::TurnToNextLeftAngleWithLeftWheel(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngleWithLeftWheel(speed, _robot.gyroSensor.get_next_angle(-round_angle), stop);
    }

    void TurnOneWheelHandler::TurnToNextRightAngleWithLeftWheel(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngleWithLeftWheel(speed, _robot.gyroSensor.get_next_angle(round_angle), stop);
    }

    void TurnOneWheelHandler::TurnToNextLeftAngleWithRightWheel(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngleWithRightWheel(speed, _robot.gyroSensor.get_next_angle(-round_angle), stop);
    }

    void TurnOneWheelHandler::TurnToNextRightAngleWithRightWheel(const int speed, const int round_angle, const bool stop)
    {
        TurnToAngleWithRightWheel(speed, _robot.gyroSensor.get_next_angle(round_angle), stop);
    }

    void TurnOneWheelHandler::turn_degrees_one_wheel(MediumMotor &motor, int speed, int degrees, const int motor_sign, const bool stop)
    {
        const int speed_sign = prepare(speed, degrees);
        if(stop)
        {
            turn_degrees_signed(motor, speed, degrees, speed_sign, motor_sign);
        }
        else
        {
            turn_degrees_stop_false(motor, speed, degrees, speed_sign, motor_sign);
        }
    }

    int TurnOneWheelHandler::get_gyro_diff(const int target_angle, const int speed_sign, const int motor_sign) const
    {
        return (target_angle - _robot.gyroSensor.get_angle()) * motor_sign * speed_sign;
    }

    int TurnOneWheelHandler::get_target_angle(const int degrees, const int speed_sign, const int motor_sign) const
    {
        return _robot.gyroSensor.get_angle() + degrees * motor_sign * speed_sign;
    }

    void TurnOneWheelHandler::turn_degrees_stop_false(MediumMotor &motor, const int speed, const int degrees, const int speed_sign, const int motor_sign)
    {
        const int target_angle = get_target_angle(degrees, speed_sign, motor_sign);
        motor.run_forever(speed * speed_sign);
        while (get_gyro_diff(target_angle, speed_sign, motor_sign) > 0)
        {
        }        
    }

    int TurnOneWheelHandler::prepare(int &speed, int &degrees)
    {
        _robot.ResetPosition();
        _robot.SetRamp(100, 100);
        _robot.SetStopAction(MediumMotor::STOP_ACTION_COAST);
        int speed_sign = 1;
        if(speed < 0 || degrees < 0)
        {
            speed_sign = -1;
            speed = abs(speed);
            degrees = abs(degrees);
        }
        return speed_sign;
    }

#pragma endregion
#pragma region TurnOneWheelLinear
    TurnOneWheelLinear::TurnOneWheelLinear(Robot &robot)
    : TurnOneWheelHandler(robot)
    {
    }

    void TurnOneWheelLinear::turn_degrees_signed(MediumMotor &motor, const int speed, const int degrees, const int speed_sign, const int motor_sign)
    {
        const int SLOWDOWNDEGREE = min(static_cast<int>(abs(static_cast<double>(degrees)) / 3.0 * 2.65), 30);
        const int MIN_SPEED = 55;
        const int ERROR_MARGIN = 1;

        const int target_angle = get_target_angle(degrees, speed_sign, motor_sign);
        
        motor.run_forever(speed * speed_sign * motor_sign);
        while (get_gyro_diff(target_angle, speed_sign, motor_sign) > SLOWDOWNDEGREE)
        {
        }
        LinearFunction func = LinearFunction::From2PointsAbs(static_cast<double>(abs(target_angle - _robot.gyroSensor.get_angle())), 0.0, static_cast<double>(motor.get_speed()), static_cast<double>(MIN_SPEED));
        while (true)
        {
            const int gyro_diff = get_gyro_diff(target_angle, speed_sign, motor_sign);
            if(gyro_diff < ERROR_MARGIN)
            {
                motor.stop();
                break;
            }
            motor.run_forever(static_cast<int>(func.Func(static_cast<double>(abs(gyro_diff))) * speed_sign));
        }
        motor.wait_until_not_moving2();        
        
    }
#pragma endregion
#pragma endregion
#pragma region Forward
#pragma region ForwardHandler
    ForwardHandler::ForwardHandler(Robot &robot)
    : _robot(robot)
    {
        reset_params();
    }

    void ForwardHandler::ForwardCmToAngle(const int speed, const double distance_cm, const int target_angle, const bool stop)
    {

        if(!stop)
        {
            const double acceleration_distance = get_acceleration_distance(distance_cm, stop);
            Acceleration(_start_speed, speed, acceleration_distance, target_angle);
            ForwardMiddle(speed, get_middle_distance(distance_cm, acceleration_distance, stop), int(target_angle));
        }
        else if(abs(distance_cm) >= 24)
        {
            const double acceleration_distance = get_acceleration_distance(distance_cm, stop);
            fprintf(stderr, "accel: %f\tmiddle: %f\tdecel: %f\n", acceleration_distance, get_middle_distance(distance_cm, acceleration_distance, stop), get_deceleartion_distance(distance_cm));
            Acceleration(_start_speed, speed, acceleration_distance, target_angle);
            ForwardMiddle(speed, get_middle_distance(distance_cm, acceleration_distance, stop), target_angle);
            Deceleration(_robot.GetSpeedAvg(), int(_slow_speed), get_deceleartion_distance(distance_cm), int(target_angle), stop);
        }
        else if(abs(distance_cm) < 24)
        {
            Acceleration(_start_speed, speed, get_acceleration_distance(distance_cm, stop), target_angle);
            Deceleration(abs(_robot.GetSpeedAvg()), int(_slow_speed), get_deceleartion_distance(distance_cm), int(target_angle), stop);
        }
    }
    int ForwardHandler::get_gyro_diff(const int target_angle) const
    {
        return target_angle - _robot.gyroSensor.get_angle();
    }
    int ForwardHandler::prepare(int &start_speed, int &max_speed, double &distance_cm)
    {
        _robot.ResetPosition();
        _robot.SetRamp(300, 150);
        int sign = 1;
        if(start_speed < 0 || max_speed < 0 || distance_cm < 0)
        {
            sign = -1;
            start_speed = abs(start_speed);
            max_speed = abs(max_speed);
            distance_cm = abs(distance_cm);
        }
        return sign;
    }
    LinearFunction ForwardHandler::get_accel_speed_func(const int start_speed, const int max_speed, const double distance_cm) const
    {
        return LinearFunction::From2PointsMaxSlope(0.0, distance_cm, static_cast<double>(start_speed), static_cast<double>(max_speed), _max_acceleration);
    }
    LinearFunction ForwardHandler::get_decel_speed_func(const int min_speed, const int start_speed, const double distance_cm) const
    {
        return LinearFunction::From2PointsMaxSlope(0.0, distance_cm - _stop_cm, static_cast<double>(min_speed), static_cast<double>(start_speed), _max_deceleration);
    }
    void ForwardHandler::set_start_speed(const int start_speed)
    {
        _start_speed = start_speed;
    }
    void ForwardHandler::set_slow_speed(const int slow_speed)
    {
        _slow_speed = slow_speed;
    }
    void ForwardHandler::set_ideal_distance(const double ideal_distance)
    {
        _ideal_distance = ideal_distance;
        update_ideal_accel_decel_distance();
    }
    void ForwardHandler::set_ideal_accel_distance(const double ideal_accel_distance)
    {
        _ideal_acceleration_distance = ideal_accel_distance;
        update_acceleration_deceleration_ratio();
        update_ideal_distance();
    }
    void ForwardHandler::set_ideal_decel_distance(const double ideal_decel_distance)
    {
        _ideal_deceleration_distance = ideal_decel_distance;
        update_acceleration_deceleration_ratio();
        update_ideal_distance();
    }
    void ForwardHandler::set_acceleration_deceleration_ratio(const double acceleration_deceleration_ratio)
    {
        _acceleration_deceleration_ratio = acceleration_deceleration_ratio;
        update_ideal_accel_decel_distance();
    }
    void ForwardHandler::reset_params()
    {
        set_start_speed(_DEFAULT_START_SPEED);
        set_slow_speed(_DEFAULT_SLOW_SPEED);
        set_ideal_distance(_DEFAULT_IDEAL_DISTANCE);
        set_acceleration_deceleration_ratio(_DEFAULT_ACCELERATION_DECELERATION_RATIO);
        _max_acceleration = _DEFAULT_MAX_ACCELERATION;
        _max_deceleration = _DEFAULT_MAX_DECELERATION;
        _stop_cm = _DEFAULT_STOP_CM;
    }
    
    double ForwardHandler::get_acceleration_distance(const double distance, const bool stop) const
    {
        if(!stop)
        {
            return min(_ideal_acceleration_distance, abs(distance) * distance / abs(distance));
        }
        else if(abs(distance) >= _ideal_distance)
        {
            return _ideal_acceleration_distance * get_distance_sign(distance);
        }
        else if(abs(distance) < _ideal_distance)
        {
            return get_acceleration_from_ratio(distance);
        }
    }
    double ForwardHandler::get_middle_distance(const double distance, const double acceleration_distance, const bool stop) const
    {
        if(!stop)
        {
            return (abs(distance) - acceleration_distance) * get_distance_sign(distance);
        }
        else
        {
            return (abs(distance) - _ideal_distance) * get_distance_sign(distance);
        }
    }
    double ForwardHandler::get_deceleartion_distance(const double distance) const
    {
        if(abs(distance) >= _ideal_distance)
        {
            return _ideal_deceleration_distance * get_distance_sign(distance);
        }
        else
        {
            return get_deceleration_from_ratio(distance);
        }
    }
    double ForwardHandler::get_acceleration_from_ratio(const double distance) const
    {
        return distance / (_acceleration_deceleration_ratio + 1.0) * _acceleration_deceleration_ratio;
    }
    double ForwardHandler::get_deceleration_from_ratio(const double distance) const
    {
        return distance / (_acceleration_deceleration_ratio + 1.0);
    }
    void ForwardHandler::update_ideal_accel_decel_distance()
    {
        _ideal_acceleration_distance = abs(get_acceleration_from_ratio(_ideal_distance));
        _ideal_deceleration_distance = abs(get_deceleration_from_ratio(_ideal_distance));
    }
    void ForwardHandler::update_acceleration_deceleration_ratio()
    {
        _acceleration_deceleration_ratio = _ideal_acceleration_distance / _ideal_deceleration_distance;
    }
    void ForwardHandler::update_ideal_distance()
    {
        _ideal_distance = _ideal_acceleration_distance + _ideal_deceleration_distance;
    }
    int ForwardHandler::get_distance_sign(const double distance) const
    {
        return distance / abs(distance);
    }
#pragma endregion
#pragma region ForwardLinearControl
    ForwardLinearControl::ForwardLinearControl(Robot &robot) 
    : ForwardHandler(robot)
    {
    }
    void ForwardLinearControl::Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle)
    {
        LinearFunction Gyro_Angle_Kp_Func(0.01, 0);
        LinearFunction Gyro_Rate_Kp_Func(0.003, 0);

        int sign = prepare(start_speed, max_speed, distance_cm);
        LinearFunction speed_func = get_accel_speed_func(start_speed, max_speed, distance_cm);
        while (abs(_robot.GetPositionSumCm()) / 2 < distance_cm)
        {
            const int gyro_correction = get_accel_gyro_correction(target_angle, Gyro_Angle_Kp_Func, Gyro_Rate_Kp_Func);
            _robot.RunBothMotors(get_accel_speeds(start_speed, max_speed, speed_func, gyro_correction, sign));
        }
    }
    void ForwardLinearControl::ForwardMiddle(int speed, double distance_cm, const int target_angle)
    {
        int placeholder = 0;
        const int sign = prepare(speed, placeholder, distance_cm);
        const double GYRO_KP = 20.0;
        const double MOTOR_KP = 0.7;
        while (abs(_robot.GetPositionSumCm()) / 2 < distance_cm)
        {
            const int diff = static_cast<int>(get_gyro_diff(target_angle) * GYRO_KP - _robot.GetPositionDiffAngle() * MOTOR_KP);
            _robot.RunBothMotors(sign * speed + diff, sign * speed - diff);
        }
        
    }
    void ForwardLinearControl::Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop)
    {
        LinearFunction Gyro_Angle_Kp_Func(0.005, 0.5);
        LinearFunction Gyro_Rate_Kp_Func(0, 0);

        _robot.SetStopAction(MediumMotor::STOP_ACTION_BRAKE);
        int sign = prepare(min_speed, start_speed, distance_cm);

        LinearFunction speed_func = get_decel_speed_func(min_speed, start_speed, distance_cm);

        double left_cm_left = 20.0;
        double right_cm_left = 20.0;

        while (left_cm_left > _stop_cm && right_cm_left > _stop_cm)
        {
            left_cm_left = _robot.leftMotor.get_cm_left(distance_cm);
            right_cm_left = _robot.rightMotor.get_cm_left(distance_cm);
            const double avg_cm_left = (left_cm_left + right_cm_left) / 2;

            const double abs_speed_avg = static_cast<double>(abs(_robot.GetSpeedAvg()));

            pair<int, int> gyro_values = _robot.gyroSensor.get_angle_and_rate();
            const double gyro_correction = ((target_angle - gyro_values.first) * Gyro_Angle_Kp_Func.Func(abs_speed_avg) - gyro_values.second * Gyro_Rate_Kp_Func.Func(abs_speed_avg));
            // const double gyro_correction = ((target_angle - gyro_values.first) * Gyro_Angle_Kp_Func.Func(abs_speed_avg) - gyro_values.second * Gyro_Rate_Kp_Func.Func(abs_speed_avg)) * sign;

            const int left_speed = max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left))) * sign + gyro_correction;
            const int right_speed = max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left))) * sign - gyro_correction;

            // const int left_speed = max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left)) + gyro_correction) * sign;
            // const int right_speed = max(min_speed, static_cast<int>(speed_func.Func(avg_cm_left)) - gyro_correction) * sign;
        }
        if(stop)
        {
            _robot.StopBothMotors();
            _robot.waitUntilNotMoving2();
        }
    }
    int ForwardLinearControl::get_accel_gyro_correction(const int target_angle, LinearFunction& gyro_angle_kp_func, LinearFunction& gyro_rate_kp_func) const
    {
        const int abs_avg_speed = abs(_robot.GetSpeedAvg());
        const pair<int,int> gyro_values = _robot.gyroSensor.get_angle_and_rate();

        const double rate_diff = gyro_values.second * gyro_rate_kp_func.Func(static_cast<double>(abs_avg_speed));
        const double angle_diff = (target_angle - gyro_values.first) * gyro_angle_kp_func.Func(abs_avg_speed);

        return static_cast<int>(round(rate_diff + angle_diff));
    }
    pair<int, int> ForwardLinearControl::get_accel_speeds(const int start_speed, const int max_speed, LinearFunction &speed_func, const int gyro_correction, const int sign) const
    {
        pair<int, int> p;
        if(gyro_correction <= _GYRO_CORRECTION_THRESHOLD)
        {
            p.first = min(max_speed, start_speed + static_cast<int>(speed_func.Func(abs(_robot.leftMotor.get_position_cm())))) * sign + gyro_correction;
            p.second = min(max_speed, start_speed + static_cast<int>(speed_func.Func(abs(_robot.rightMotor.get_position_cm())))) * sign - gyro_correction;
        }
        else
        {
            const double avg_pos = _robot.GetAbsPositionSumCm() / 2;
            p.first = min(max_speed, start_speed + static_cast<int>(speed_func.Func(avg_pos))) * sign + gyro_correction;
            p.second = min(max_speed, start_speed + static_cast<int>(speed_func.Func(avg_pos))) * sign - gyro_correction;
        }
        return p;
    }
#pragma endregion
#pragma region ForwardPIDControl
    ForwardPIDControl::ForwardPIDControl(Robot &robot) : ForwardHandler(robot)
    {
    }
    void ForwardPIDControl::Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle)
    {
        const int sign = prepare(start_speed, max_speed, distance_cm);
        LinearFunction speed_func = get_accel_speed_func(start_speed, max_speed, distance_cm);
        PIDController pid(1.5, 0.4, 0.04, target_angle);
        LinearFunction correction_weight_func(0, 1);

        while (true)
        {
            const double avg_pos = _robot.GetAbsPositionSumCm() / 2;
            if(avg_pos >= distance_cm)
            {
                break;
            }
            const int correction = static_cast<int>(min(1.0, correction_weight_func.Func(static_cast<double>(_robot.GetSpeedAbsAvg()))) * pid.GetCorrection(static_cast<double>(_robot.GetPositionDiffAngle())));
            const int speed = static_cast<int>(speed_func.Func(avg_pos)) * sign;
            _robot.RunBothMotors(speed, speed);
        }
        
    }
    void ForwardPIDControl::ForwardMiddle(int speed, double distance_cm, const int target_angle)
    {
        int placeholder = 0;
        const int sign = prepare(speed, placeholder, distance_cm);
        PIDController pid(5.0, 0.1, 0.01, target_angle);

        while (_robot.GetAbsPositionSumCm() / 2 < distance_cm)
        {
            const int correction = static_cast<int>(pid.GetCorrection(_robot.gyroSensor.get_angle()));
            _robot.RunBothMotors(sign * speed + correction, sign * speed - correction);
        }   
    }
    void ForwardPIDControl::Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop)
    {
        _robot.SetStopAction(MediumMotor::STOP_ACTION_BRAKE);
        const int sign = prepare(min_speed, start_speed, distance_cm);

        LinearFunction speed_func = get_decel_speed_func(min_speed, start_speed, distance_cm);
        PIDController pid(5.0, 0.1, 0.01, target_angle);
        LinearFunction correction_weight_func(0, 1);

        while (true)
        {
            const double avg_cm_left = (abs(_robot.leftMotor.get_cm_left(distance_cm)) + abs(_robot.rightMotor.get_cm_left(distance_cm))) / 2;
            const int correction = static_cast<int>(min(1.0, correction_weight_func.Func(_robot.GetSpeedAbsAvg())) * (pid.GetCorrection(static_cast<double>(_robot.gyroSensor.get_angle()))));
            const int speed = speed_func.Func(avg_cm_left) * sign;
            _robot.RunBothMotors(speed + correction, speed - correction);
            if(avg_cm_left < _stop_cm)
            {
                break;
            }
        }
        
        if(stop)
        {
            _robot.StopBothMotors();
            _robot.waitUntilNotMoving2();
        }
    }
#pragma endregion
#pragma endregion

#pragma region MovementTests

    
    const string MovementTester::_HEADER_LINE = "Target_Gyro_Angle;Target_Left_Position;Target_Right_Position;Gyro_Angle;_Left_Position;Right_Position";

    MovementTester::MovementTester(Robot &robot)
    : _robot(robot)
    {
    }
    void MovementTester::Test(const int amount, const int speed)
    {
        _robot.DebugText(_HEADER_LINE);
        for (int i = 0; i < amount; i++)
        {
            test_movement(speed);
        }
        _movement_test_data.Debug(_robot);
    }
#pragma region MovementTestData
    void MovementTestData::AddCurrentData(Robot &robot, RobotData target_data)
    {
        _data.emplace_back(target_data ,RobotData(robot));        
    }

    void MovementTestData::Print()
    {
        for (pair<RobotData, RobotData> data : _data)
        {
            data.first.Print();
            fprintf(stderr, ";");
            data.second.Print();
            fprintf(stderr, "\n");
        }
    }
    void MovementTestData::Debug(Robot& robot)
    {
        for (pair<RobotData, RobotData> data : _data)
        {
            data.first.Debug(robot);
            robot.DebugText(";");
            data.second.Debug(robot);
            robot.DebugText("\n");
        }
    }

#pragma endregion
#pragma region TurnOneWheelTests
    TurnOneWheelGyroTest::TurnOneWheelGyroTest(Robot &robot)
    : MovementTester(robot)
    {
    }
    void TurnOneWheelGyroTest::test_movement(const int speed)
    {
        test_left_turn(speed);
        test_right_turn(speed);
    }
    void TurnOneWheelGyroTest::test_left_turn(const int speed)
    {
        const int turn_amount = Random::GetInstance().GetInt(20, 90);
        RobotData target_angle(_robot.gyroSensor.get_angle() + turn_amount * (turn_amount / abs(turn_amount)), turn_amount * MediumMotor::_DEGREE_TO_CM, 0);
        _robot.TurnLeftOneWheel(speed, turn_amount);
        _movement_test_data.AddCurrentData(_robot, target_angle);
        _robot.ResetPosition();
    }
    void TurnOneWheelGyroTest::test_right_turn(const int speed)
    {
        const int turn_amount = Random::GetInstance().GetInt(20, 90);
        RobotData target_angle(_robot.gyroSensor.get_angle() - turn_amount * (turn_amount / abs(turn_amount)), 0, turn_amount * MediumMotor::_DEGREE_TO_CM);
        _robot.TurnRightOneWheel(speed, turn_amount);
        _movement_test_data.AddCurrentData(_robot, target_angle);
        _robot.ResetPosition();
    }
#pragma endregion
#pragma endregion

}

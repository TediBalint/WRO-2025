#pragma once

#include <cmath>
#include "math.h"
#include <utility>
#include "ev3fast.h"
#include <vector>

namespace robot
{

class Robot;
class RobotData;

using namespace math;
using namespace std;
using namespace ev3fast;

#pragma region Turn
class TurnHandler
{
    public:
        TurnHandler(Robot& robot);
        virtual ~TurnHandler() = default;
        inline void TurnLeft(const int speed, const int degrees, const bool stop = true){turn_degrees(speed, -degrees, stop);}
        inline void TurnRight(const int speed, const int degrees, const bool stop = true){turn_degrees(speed, degrees, stop);}
        void TurnToAngle(int speed, int target_angle, bool stop = true);

        inline void TurnToNextAngleLeft(const int speed, const int angle, const bool stop = true){turn_to_next_angle(speed, -angle, stop);}
        inline void TurnToNextAngleRight(const int speed, const int angle, const bool stop = true){turn_to_next_angle(speed, angle, stop);}

    protected:

        // SPEED & DEGREES ARE BOTH POSITIVE, SIGN IS + FOR RIGHT - FOR LEFT
        virtual void turn_signed_degrees(const int speed, const int degrees, const int sign) = 0;
        void turn_degrees(int speed, int degrees, const bool stop);
        void turn_degrees_stop_false(const int speed, const int degrees, const int sign);
        void turn_to_next_angle(const int speed, const int round_angle, const bool stop);

        inline int get_target_angle(const int degrees, const int sign) const;
        inline int get_gyro_diff(const int target_angle, const int sign) const;

        int prepare(int& speed, int& degrees);
        Robot& _robot;

};

class TurnLinear : public TurnHandler
{
    public:
        TurnLinear(Robot& robot);
    protected:
        void turn_signed_degrees(const int speed, const int degrees, const int sign) override;

};

class TurnPid : public TurnHandler
{
    public:
        TurnPid(Robot& robot);
    protected:
        void turn_signed_degrees(const int speed, const int degrees, const int sign) override;
};
#pragma endregion
#pragma region TurnOneWheel
class TurnOneWheelHandler
{
    public:
        TurnOneWheelHandler(Robot& robot);
        virtual ~TurnOneWheelHandler() = default;

        void TurnLeftOneWheel(const int speed, const int degrees, const bool stop = true);
        void TurnRightOneWheel(const int speed, const int degrees, const bool stop = true);

        void TurnToAngleWithRightWheel(const int speed, const int angle, const bool stop = true);
        void TurnToAngleWithLeftWheel(const int speed, const int angle, const bool stop = true);

        void TurnToNextLeftAngleWithLeftWheel(const int speed, const int round_angle, const bool stop = true);
        void TurnToNextRightAngleWithLeftWheel(const int speed, const int round_angle, const bool stop = true);
        void TurnToNextLeftAngleWithRightWheel(const int speed, const int round_angle, const bool stop = true);
        void TurnToNextRightAngleWithRightWheel(const int speed, const int round_angle, const bool stop = true);
    protected:
        void turn_degrees_one_wheel(MediumMotor& motor, int speed, int degrees, const int motor_sign, const bool stop);
        int get_gyro_diff(const int target_angle, const int speed_sign, const int motor_sign) const;
        int get_target_angle(const int degrees, const int speed_sign, const int motor_sign) const;

        Robot& _robot;
    private:
        constexpr static int _LEFT_MOTOR_SIGN =  1;
        constexpr static int _RIGHT_MOTOR_SIGN = -1;
        void turn_degrees_stop_false(MediumMotor& motor, const int speed, const int degrees, const int speed_sign, const int motor_sign);
        virtual void turn_degrees_signed(MediumMotor& motor, const int speed, const int degrees, const int speed_sign, const int motor_sign) = 0;
        int prepare(int& speed, int& degrees);

};
class TurnOneWheelLinear : public TurnOneWheelHandler
{
    public:
        TurnOneWheelLinear(Robot& robot);
    protected:
        void turn_degrees_signed(MediumMotor& motor, const int speed, const int degrees, const int speed_sign, const int motor_sign);
};
#pragma endregion
#pragma region Forward
class ForwardHandler
{
    public:
        ForwardHandler(Robot& robot);

        virtual void Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle) = 0;
        virtual void ForwardMiddle(int speed, double distance_cm, const int target_angle) = 0;
        virtual void Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop) = 0;
        void ForwardCmToAngle(const int speed, const double distance_cm, const int target_angle, const bool stop);

    protected:
        int get_gyro_diff(const int target_angle) const;
        int prepare(int& start_speed, int& max_speed, double& distance_cm);

        LinearFunction get_accel_speed_func(const int start_speed, const int max_speed, const double distance_cm) const;
        LinearFunction get_decel_speed_func(const int min_speed, const int start_speed, const double distance_cm) const;

        void set_start_speed(const int start_speed);
        void set_slow_speed(const int slow_speed);

        void set_ideal_distance(const double ideal_distance);
        void set_ideal_accel_distance(const double ideal_accel_distance);
        void set_ideal_decel_distance(const double ideal_decel_distance);

        void set_acceleration_deceleration_ratio(const double acceleration_deceleration_ratio);

        void reset_params();

        Robot& _robot;

        double _max_acceleration;
        double _max_deceleration;
        double _stop_cm;
    private:

        constexpr static int _DEFAULT_START_SPEED = 60;
        constexpr static int _DEFAULT_SLOW_SPEED = 50;
        constexpr static double _DEFAULT_MAX_ACCELERATION = 150.0;
        constexpr static double _DEFAULT_MAX_DECELERATION = 80.0;
        constexpr static double _DEFAULT_STOP_CM = 0.2;
        constexpr static double _DEFAULT_IDEAL_DISTANCE = 24.0;
        constexpr static double _DEFAULT_ACCELERATION_DECELERATION_RATIO = 1.0/2.0;

        int _start_speed;
        int _slow_speed;

        double _ideal_distance;
        double _ideal_deceleration_distance;
        double _ideal_acceleration_distance;
        double _acceleration_deceleration_ratio;
        
        double get_acceleration_distance(const double distance, const bool stop) const;
        double get_middle_distance(const double distance, const double acceleration_distance, const bool stop) const;
        double get_deceleartion_distance(const double distance) const;

        double get_acceleration_from_ratio(const double distance) const;
        double get_deceleration_from_ratio(const double distance) const;

        void update_ideal_accel_decel_distance();
        void update_acceleration_deceleration_ratio();
        void update_ideal_distance();

        int get_distance_sign(const double distance) const;
};
class ForwardLinearControl : public ForwardHandler
{
    public:
        ForwardLinearControl(Robot& robot);
        void Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle) override;
        void ForwardMiddle(int speed, double distance_cm, const int target_angle) override;
        void Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop) override;

    private:
        constexpr static int _GYRO_CORRECTION_THRESHOLD = 5;

        int get_accel_gyro_correction(const int target_angle, LinearFunction& gyro_angle_kp_func, LinearFunction& gyro_rate_kp_func) const;
        pair<int, int> get_accel_speeds(const int start_speed, const int max_speed, LinearFunction& speed_func, const int gyro_correction, const int sign) const;
};

class ForwardPIDControl : public ForwardHandler
{
    public:
        ForwardPIDControl(Robot& robot);
        void Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle) override;
        void ForwardMiddle(int speed, double distance_cm, const int target_angle) override;
        void Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop) override;
};



#pragma endregion
#pragma region MovementTests


class MovementTestData
{
    public:
        void AddCurrentData(Robot& robot, RobotData target_data);
        void Print();
        void Debug(Robot& robot);
    private:
        vector<pair<RobotData, RobotData>> _data;
};

class MovementTester
{
    public:
        MovementTester(Robot& robot);
        void Test(const int amount, const int speed);

    protected:
        const static string _HEADER_LINE;

        virtual void test_movement(const int speed) = 0;
        Robot& _robot;
        MovementTestData _movement_test_data;

};

#pragma region TurnOneWheelTests
class TurnOneWheelGyroTest : public MovementTester
{
    public:
        TurnOneWheelGyroTest(Robot& robot);
    private:
        void test_movement(const int speed) override;
        void test_left_turn(const int speed);
        void test_right_turn(const int speed);
};

#pragma endregion
#pragma endregion

}

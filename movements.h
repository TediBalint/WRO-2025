#pragma once

#include <cmath>

namespace robot
{

class Robot;

#pragma region Turn
class TurnHandler
{
    public:
        TurnHandler(Robot& robot);
        virtual ~TurnHandler() = default;
        void TurnLeft(const int speed, const int degrees, const bool stop = true);
        void TurnRight(const int speed, const int degrees, const bool stop = true);
        void TurnToAngle(int speed, int target_angle, bool stop = true);

        void TurnToNextAngleLeft(const int speed, const int angle, const bool stop = true);
        void TurnToNextAngleRight(const int speed, const int angle, const bool stop = true);

    protected:

        // SPEED & DEGREES ARE BOTH POSITIVE, SIGN IS + FOR RIGHT - FOR LEFT
        virtual void turn_signed_degrees(const int speed, const int degrees, const int sign) = 0;
        void turn_degrees(int speed, int degrees, const bool stop);
        void turn_degrees_stop_false(const int speed, const int degrees, const int sign);
        void turn_to_next_angle(const int speed, const int round_angle, const bool stop);

        inline int get_target_angle(const int degrees, const int sign);
        inline int get_gyro_diff(const int target_angle, const int sign);

        int prepare(int& speed, int& degrees);
        Robot& _robot;

};

class TurnLinearSlow : public TurnHandler
{
    public:
        TurnLinearSlow(Robot& robot);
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

#pragma region Forward
class ForwardHandler
{
    public:
        ForwardHandler(Robot& robot);

        virtual void Acceleration(int start_speed, int max_speed, double distance_cm, const int target_angle) = 0;
        virtual void ForwardMiddle(int speed, double distance_cm, const int target_angle) = 0;
        virtual void Deceleration(int start_speed, int min_speed, double distance_cm, const int target_angle, const bool stop) = 0;
        void ForwardToAngle(const int speed, const double distance_cm, const int target_angle, const bool stop);

    protected:
        int get_gyro_diff(const int target_angle) const;
        int prepare(int& start_speed, int& max_speed, double& distance_cm);
        void set_start_speed(const int start_speed);
        void set_slow_speed(const int slow_speed);

        void set_ideal_distance(const double ideal_distance);
        void set_ideal_accel_distance(const double ideal_accel_distance);
        void set_ideal_decel_distance(const double ideal_decel_distance);

        void set_acceleration_deceleration_ratio(const double acceleration_deceleration_ratio);

        void reset_params();

        Robot& robot;

        double _max_acceleration;
        double _max_deceleration;
    private:

        constexpr static int _DEFAULT_START_SPEED = 60;
        constexpr static int _DEFAULT_SLOW_SPEED = 50;
        constexpr static double _DEFAULT_MAX_ACCELERATION = 150.0;
        constexpr static double _DEFAULT_MAX_DECELERATION = 80.0;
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
};

#pragma endregion

}

#ifndef FORWARDHANDLER_H
#define FORWARDHANDLER_H

#include "Robot/Robot.h"          
#include "Math/Functions/LinearFunction.h"
#include "Math/Functions/FunctionHolder.h"

namespace robot
{
    
    class Robot;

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

            MathFunctions::LinearFunction get_accel_speed_func(const int start_speed, const int max_speed, const double distance_cm) const;
            MathFunctions::LinearFunction get_decel_speed_func(const int min_speed, const int start_speed, const double distance_cm) const;

            int get_accel_gyro_correction(const int target_angle, MathFunctions::FunctionHolder& gyro_angle_kp_func, MathFunctions::FunctionHolder& gyro_rate_kp_func) const;
            std::pair<int, int> get_accel_speeds(const int start_speed, const int max_speed, MathFunctions::FunctionHolder& speed_func, const int gyro_correction, const int sign) const;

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
            
            constexpr static int _GYRO_CORRECTION_THRESHOLD = 5;

    };
}

#endif // FORWARDHANDLER_H
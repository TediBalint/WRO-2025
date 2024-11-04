namespace Robot
{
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
}
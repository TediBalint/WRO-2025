namespace Robot
{
    class UtilityMotors
    {
        public:
            MediumMotor lifterMotor;
            MediumMotor grabberMotor;
            UtilityMotors(const string& grabber_port, const string& lifter_port);

            void lift(const int position, const bool wait = true, const int speed_sp = 800);
            void grab(const int speed_sp = 800, const int hold_speed = 400);
            void release(const int position, const int speed_sp = 800, const bool wait = true);

        protected:
            void reset();
        private:
            void grabber_move(const int position, const int speed_sp, const bool wait);
    };
}
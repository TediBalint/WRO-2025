namespace Robot
{
    class TurnOneWheelLinear : public TurnOneWheelHandler
    {
        public:
            TurnOneWheelLinear(Robot& robot);
        protected:
            void turn_degrees_signed(MediumMotor& motor, const int speed, const int degrees, const int speed_sign, const int motor_sign);
    };
}
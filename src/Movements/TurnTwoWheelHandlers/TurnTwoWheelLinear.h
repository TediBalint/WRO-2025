namespace Robot
{
    class TurnTwoWheelLinear : public TurnTwoWheelHandler
    {
        public:
            TurnLinear(Robot& robot);
        protected:
            void turn_signed_degrees(const int speed, const int degrees, const int sign) override;
    };
}
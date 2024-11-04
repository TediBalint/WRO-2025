namespace Robot
{
    class TurnTwoWheelPid : public TurnTwoWheelHandler
    {
        public:
            TurnPid(Robot& robot);
        protected:
            void turn_signed_degrees(const int speed, const int degrees, const int sign) override;
    };
}

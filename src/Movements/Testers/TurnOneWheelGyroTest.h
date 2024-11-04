namespace Robot
{
    class TurnOneWheelGyroTest : public MovementTester
    {
        public:
            TurnOneWheelGyroTest(Robot& robot);
        private:
            void test_movement(const int speed) override;
            void test_left_turn(const int speed);
            void test_right_turn(const int speed);
    };
}
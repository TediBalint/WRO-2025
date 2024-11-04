namespace Robot
{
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
}
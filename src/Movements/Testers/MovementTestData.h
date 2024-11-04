namespace Robot
{
    class MovementTestData
    {
        public:
            void AddCurrentData(Robot& robot, RobotData target_data);
            void Print();
            void Debug(Robot& robot);
        private:
            vector<pair<RobotData, RobotData>> _data;
    };
}
namespace Robot
{
    class RobotTurnFunction : public RobotFunction
    {
        public:
            RobotTurnFunction(const string& func_string);
            void Execute() override;
    };
}
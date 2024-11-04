namespace Robot
{
    class RobotForwardFunction : public RobotFunction
    {
        public:
            RobotForwardFunction(const string& func_string);
            void Execute() override;
    };
}
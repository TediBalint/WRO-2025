namespace Robot
{
    class RobotProgram
    {
        public:
            void Execute();
            RobotProgram(const string& path);
        
        private:
            string _path;
            vector<unique_ptr<RobotFunction>> _robot_funcs;
            void Parse();
    };
}
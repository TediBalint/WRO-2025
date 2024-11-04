namespace Robot
{
    class RobotFunctionFactory 
    {
        public:
            static void RegisterFuncs();
            static unique_ptr<RobotFunction> Create(const string& func_string);
        private:
            static unordered_map<string, function<unique_ptr<RobotFunction>(const string&)>>& GetRegistry();
            static void Register(const string& name, function<unique_ptr<RobotFunction>(const string&)> creator);
    };
}
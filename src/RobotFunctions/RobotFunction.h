namespace Robot
{
    class RobotFunction
    {
        public:
            virtual void Execute() = 0;
            RobotFunction(const string& func_string);
            RobotFunction(const string& func, const vector<int>& params);
            string To_String();

        protected:
            string _func;
            vector<int> _params;
        private:
            void Parse(const string& func_string);
    };
}
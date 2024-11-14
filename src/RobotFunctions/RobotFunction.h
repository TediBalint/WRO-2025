#ifndef ROBOTFUNCTION_H
#define ROBOTFUNCTION_H

#include <string>
#include <vector>

namespace robot
{
    class RobotFunction
    {
        public:
            virtual void Execute() = 0;
            RobotFunction(const std::string& func_string);
            RobotFunction(const std::string& func, const std::vector<int>& params);
            std::string To_String();

        protected:
            std::string _func;
            std::vector<int> _params;
        private:
            void Parse(const std::string& func_string);
    };
}

#endif // ROBOTFUNCTION_H

#ifndef FUZZYCONTROL_H
#define FUZZYCONTROL_H

#include <string>
#include <vector>

namespace MotorControl
{
    class FuzzyControl
    {
        public:
            FuzzyControl(const std::string& file_name);
            FuzzyControl(const std::vector<int>& values);
            double GetCorrection(const int measured_value) const;
        private:
            static const std::string FUZZY_DIR_BASE;
            void read_file(const std::string& file_name);
            std::vector<int> _values;
    };
}

#endif // FUZZYCONTROL_H

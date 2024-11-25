#ifndef FORWARDHANDLERSETTING_H
#define FORWARDHANDLERSETTING_H

#include <string>
#include <vector>
#include <utility>
#include <sstream>
#include <stdexcept>
#include <fstream>
#include "EV3Fast/Funcs.h"

namespace robot
{
    class ForwardHandlerSetting
    {
        public:
            ForwardHandlerSetting(std::string file_name);
            void SaveToFile(std::string file_name);
            
            inline int GetStartSpeed(){return _start_speed;}
            inline int GetSlowSpeed(){return _slow_speed;}
            inline double GetStopCm(){return _stop_cm;}

            inline double GetIdealDecelDistance() {return _ideal_distance / (_acel_decel_ratio + 1.0);}
            double GetIdealAcelDistance() {return _ideal_distance / (_acel_decel_ratio + 1.0) * _acel_decel_ratio;}

        protected:
            virtual void load_from_file(std::string file_name);
            virtual std::string to_string() const;

            std::string string_from_pair_vector(std::vector<std::pair<std::string, int>> v_pair) const;

            int _start_speed = 60;
            int _slow_speed = 50;
            double _stop_cm = 0.2;

        private:
            double _ideal_distance = 24.0;
            double _acel_decel_ratio = 1.0/2.0;

            template <typename T>
            T extract_data(std::ifstream& stream) 
            {
                std::string line;
                if(!getline(stream, line)) throw std::invalid_argument("End of line in ForwardHandlerSetting/load_from_file");

                std::vector<std::string> parts = ev3fast::split(line, ':');
                if (parts.size() != 2) 
                {
                    throw std::invalid_argument("Line is not in the expected format 'attr_name:data'.");
                }
                std::string dataStr = parts[1];
                dataStr.erase(0, dataStr.find_first_not_of(" \t")); 
                dataStr.erase(dataStr.find_last_not_of(" \t") + 1);

                std::istringstream iss(dataStr);
                T value;
                if (!(iss >> value))
                {
                    throw std::invalid_argument("Failed to convert data to the specified type.");
                }
                return value;
            }
    };  
}

#endif // FORWARDHANDLERSETTING_H
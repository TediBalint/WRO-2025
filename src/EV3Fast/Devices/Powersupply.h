#ifndef POWERSUPPLY_H
#define POWERSUPPLY_H

#include "EV3Fast/Device.h"
#include "EV3Fast/Funcs.h"

namespace ev3fast
{
    class PowerSupply : public Device
    {
        private:
            int _fd_current_now;
            int _fd_voltage_now;
            int _fd_voltage_max_design;
            int _fd_voltage_min_design;
            int _fd_technology;
            int _fd_type;

            // in microamps
            inline int get_measured_current() const
            {
                return fast_atoi(read_c_string(_fd_current_now, 10));
            }
            // in microvolts
            inline int get_measured_voltage() const
            {
                return fast_atoi(read_c_string(_fd_voltage_now, 10));
            }
            inline int get_max_voltage() const
            {
                return fast_atoi(read_c_string(_fd_voltage_max_design, 10));
            }
            inline int get_min_voltage() const
            {
                return fast_atoi(read_c_string(_fd_voltage_min_design, 10));
            }
            inline std::string get_technology() const
            {
                return readString(_fd_technology, 10);
            }
            inline std::string get_type() const
            {
                return readString(_fd_type, 10);
            }
            

        public:
            PowerSupply();
            ~PowerSupply() override;
            
            inline double get_measured_amps() const
            {
                return static_cast<double>(get_measured_current()) / 1000000.0;
            }
            inline double get_measured_volts() const
            {
                return static_cast<double>(get_measured_voltage()) / 1000000.0;
            }

            void battery_check();
            static PowerSupply battery;
            static constexpr const double MIN_VOLTAGE = 7.6;
    };
}

#endif // !POWERSUPPLY_H

#include "PowerSupply.h"
#include "EV3Fast/Sound.h"

namespace ev3fast
{
    void PowerSupply::battery_check()
    {
        for (int i = 0; i < 3; i++)
        {
            if(battery.get_measured_volts() < MIN_VOLTAGE)
            {
                Sound::speak("low voltage", true);
            }
            else
            {
                break;
            }
        }
    }

    PowerSupply::PowerSupply() : Device("/sys/class/power_supply/lego-ev3-battery/", "lego-ev3-battery")
    {
        _fd_current_now = open_fd("current_now", O_RDONLY);
        _fd_voltage_now = open_fd("voltage_now", O_RDONLY);
        _fd_voltage_max_design = open_fd("voltage_max_design", O_RDONLY);
        _fd_voltage_min_design = open_fd("voltage_min_design", O_RDONLY);
        _fd_technology = open_fd("technology", O_RDONLY);
        _fd_type = open_fd("type", O_RDONLY);
    }
    PowerSupply::~PowerSupply()
    {
        close(_fd_current_now);
        close(_fd_voltage_now);
        close(_fd_voltage_max_design);
        close(_fd_voltage_min_design);
        close(_fd_technology);
        close(_fd_type);
    }


    PowerSupply PowerSupply::battery;
}
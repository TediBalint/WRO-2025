#include "Led.h"
#include <fcntl.h>    
#include <unistd.h>
#include <cstdio>


namespace ev3fast
{
    Led::Led(const std::string& name) : Device(name, "/sys/class/leds/", "lego-ev3-led", std::map<std::string, std::set<std::string>>())
    {
        _fd_max_brightness = open_fd("max_brightness", O_RDONLY);
        _fd_brightness = open_fd("brightness", O_RDWR);
        _fd_trigger = open_fd("trigger", O_RDWR);
        // _fd_delay_on = open_fd("delay_on", O_RDWR);
        // _fd_delay_off = open_fd("delay_off", O_RDWR); doesnt work for some reason 
    } // driver_name is probably wrong
    Led::~Led()
    {
        close(_fd_max_brightness);
        close(_fd_brightness);
        close(_fd_trigger);
    }
    // int Led::get_delay_on() const
    // {
    //     int fd = _fd.find("delay_on")->second;
    //     lseek(fd, 0, SEEK_SET);
    //     return std::stoi(readString(fd, 40));
    // }
    // Led &Led::set_delay_on(const int value)
    // {
    //     char* buffer = new char[5];
    //     sprintf(buffer, "%d", value);
    //     write_c_string("delay_on", buffer);
    //     return *this;
    // }
    // int Led::get_delay_off() const
    // {
    //     int fd = _fd.find("delay_off")->second;
    //     lseek(fd, 0, SEEK_SET);
    //     return std::stoi(readString(fd, 40));
    // }
    // Led &Led::set_delay_off(const int value)
    // {
    //     char* buffer = new char[5];
    //     sprintf(buffer, "%d", value);
    //     write_c_string("delay_off", buffer);
    //     return *this;
    // }
    void Led::all_off()
    {
        red_left.off();
        red_right.off();
        green_left.off();
        green_right.off();
    }
    void Led::set_all(const int red, const int green)
    {
        red_left.set_brightness(red);
        red_right.set_brightness(red);
        green_left.set_brightness(green);
        green_right.set_brightness(green);
    }

    void Led::start_movement()
    {
        set_all(128, 80);
    }

    void Led::end_movement()
    {
        set_all(0, 128);
    }

    Led Led::red_left{"led0:red:brick-status"};
    Led Led::red_right{"led1:red:brick-status"};
    Led Led::green_left{"led0:green:brick-status"};
    Led Led::green_right{"led1:green:brick-status"};

}


#ifndef LED_H
#define LED_H

#include <string> 
#include <map>       
#include <set>
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Device.h"
#include "EV3Fast/Cache.h"

namespace ev3fast
{
    class Led : public Device
    {
    
        private:
            int _fd_max_brightness;
            int _fd_brightness;
            int _fd_trigger;
            int _fd_delay_on;
            int _fd_delay_off;

        public:
            Led(const std::string& name);
            ~Led() override;

            inline int get_max_brightness() const
            {
                return fast_atoi(read_c_string(_fd_max_brightness, 4));
            }

            inline int get_brightness() const
            {
                return fast_atoi(read_c_string(_fd_brightness, 4));
            }
            inline Led& set_brightness(const int value)
            {
                write_c_string(_fd_brightness, Cache::get_cached_char(value));
                return *this;
            }

            inline std::string get_triggers() const
            {
                return rstrip(readString(_fd_trigger, 100));
            }

            inline std::string get_trigger() const
            {
                return readString(_fd_trigger, 10);
            }
            inline Led& set_trigger(const char* value)
            {
                write_c_string(_fd_trigger, value);
                return *this;
            }
                
            // int get_delay_on() const;
            // Led& set_delay_on(const int value);

            // int get_delay_off() const;
            // Led& set_delay_off(const int value);

            inline double get_brightness_pct() const
            {
                return static_cast<double>(get_brightness()) / get_max_brightness();
            }
            inline Led& set_brightness_pct(double value)
            {
                return set_brightness(value * get_max_brightness());
            }

            inline void on()
            {
                set_brightness(get_max_brightness()); 
            }
            inline void off()
            {
                set_brightness(0);
            }

            // void flash(const unsigned on_ms, const unsigned off_ms);

            static void all_off();
            static void set_all(const int red, const int green);
            static void start_movement();
            static void end_movement();

            static Led red_left;
            static Led red_right;
            static Led green_left;
            static Led green_right;
            
    };
}

#endif // LED_H

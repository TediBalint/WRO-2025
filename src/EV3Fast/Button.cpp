#include "Button.h"  
#include <iostream>        
#include <array>        
#include <algorithm>    

#include <fcntl.h>       
#include <unistd.h>      
#include <sys/ioctl.h>  
#include <linux/input.h>

namespace ev3fast
{
    static const int bits_per_long = sizeof(long) * 8;
    
    Button::file_descriptor::file_descriptor(const char *path, int flags)
        : _fd(open(path, flags)){}
    Button::file_descriptor::~file_descriptor() 
    {
        if (_fd != -1) close(_fd);
    }
    Button::Button(int bit)
        : _bit(bit),
        _buf((KEY_CNT + bits_per_long - 1) / bits_per_long),
        _fd( new file_descriptor("/dev/input/by-path/platform-gpio_keys-event", O_RDONLY) ){ }

    bool Button::pressed() const 
    {
    #ifndef NO_LINUX_HEADERS
        if (ioctl(*_fd, EVIOCGKEY(_buf.size()), _buf.data()) < 0) 
        {
            // handle error
        }
    #endif
        return (_buf[_bit / bits_per_long] & 1 << (_bit % bits_per_long));
    }

    bool Button::process() 
    {
        bool new_state = pressed();

        if (new_state != _state) 
        {
            _state = new_state;
            if (onclick) onclick(new_state);
            return true;
        }

        return false;
    }

    #ifndef NO_LINUX_HEADERS
    Button Button::back (KEY_BACKSPACE);
    Button Button::left (KEY_LEFT);
    Button Button::right(KEY_RIGHT);
    Button Button::up   (KEY_UP);
    Button Button::down (KEY_DOWN);
    Button Button::enter(KEY_ENTER);
    #endif

    bool Button::process_all() 
    {
        std::array<bool, 6> changed{{
            back. process(),
                left. process(),
                right.process(),
                up.   process(),
                down. process(),
                enter.process()
        }};
        return std::any_of(changed.begin(), changed.end(), [](bool c){ return c; });
    }
}
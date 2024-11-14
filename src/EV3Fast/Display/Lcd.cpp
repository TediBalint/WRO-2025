#include "Lcd.h"
#include <fcntl.h>     
#include <sys/mman.h>  
#include <sys/ioctl.h>
#include <unistd.h>    
#include <cstdio>     
#include <cstdlib> 

namespace ev3fast
{
    
    Lcd::Lcd() :
        _fb(nullptr), _fbsize(0), _llength(0), _xres(0), _yres(0), _bpp(0)
    {
        init();
        set_font(&Font::Large);
        fill(0xFF);
    }
    Lcd::~Lcd() 
    {
        deinit();
    }
    void Lcd::fill(unsigned char pixel) 
    {
        if (_fb && _fbsize) 
        {
            memset(_fb, pixel, _fbsize);
        }
    }
    void Lcd::set_font(const Font* font)
    {
        _font = font;
    }
    void Lcd::display_text(const int32_t start_x, const int32_t start_y, const char* text, const uint32_t color) 
    {
        if (!_font) return;

        int overlap = 0;
        for (int32_t i = 0; text[i]; i++) {
            if (text[i] < ' ' || text[i] > 127) {
                continue; 
            }

            int32_t c_x = ((text[i] - ' ') % 16) * _font->_letter_width;
            int32_t c_y = ((text[i] - ' ') / 16) * _font->_letter_height;

            for (int32_t a = 0; a < _font->_letter_width; a++) {
                int32_t X = start_x + (i * _font->_letter_width + a) % (get_resolution_x() - start_x);
                overlap = (i * _font->_letter_width + a) / (get_resolution_x() - start_x);

                for (int32_t b = 0; b < _font->_letter_height; b++) {
                    int32_t Y = start_y + b + overlap * (_font->_letter_height + 3); // 3 is start_y margin between chars;
                    if (Y < 0 || Y >= get_resolution_y()) 
                    {
                        break;
                    }
                    if (_font->get_pixel(c_x + a, c_y + b)) 
                    {
                        set_pixel(X, Y, color); 
                    }
                }
            }
        }
    }
    void Lcd::init()
    {
        using namespace std;

    #ifdef _LINUX_FB_H
        int fbf = open("/dev/fb0", O_RDWR);
        if (fbf < 0)
            return;

        fb_fix_screeninfo i;
        if (ioctl(fbf, FBIOGET_FSCREENINFO, &i) < 0)
            return;

        _fbsize  = i.smem_len;
        _llength = i.line_length;

        _fb = (uint32_t*)mmap(NULL, _fbsize, PROT_READ|PROT_WRITE, MAP_SHARED, fbf, 0);
        if (_fb == nullptr)
            return;

        fb_var_screeninfo v;

        if (ioctl(fbf, FBIOGET_VSCREENINFO, &v) < 0)
            return;

        _xres = v.xres;
        _yres = v.yres;
        _bpp  = v.bits_per_pixel;
    #endif
    }
    void Lcd::deinit() 
    {
        if (_fb) 
        {
            munmap(_fb, 0);
        }
        _fbsize = 0;
    }
}
#ifndef LCD_H
#define LCD_H

#include <cstdint>
#include <cstring>  
#include "Font.h"

namespace ev3fast
{
    class Lcd 
    {
        public:

            Lcd();
            ~Lcd();

            bool is_available() const { return _fb != nullptr; }

            uint32_t get_resolution_x()   const { return _xres; }
            uint32_t get_resolution_y()   const { return _yres; }
            uint32_t get_bits_per_pixel() const { return _bpp; }

            uint32_t get_frame_buffer_size() const { return _fbsize; }
            uint32_t get_line_length()       const { return _llength; }

            uint32_t *get_frame_buffer() { return _fb; }

            void fill(unsigned char color);
            void set_font(const Font* font);

            inline void set_pixel(const int32_t x, const int32_t y, const uint32_t color)
            {
                _fb[x + y * (get_line_length() / (get_bits_per_pixel() / 8))] = color;
            }
            void display_text(const int32_t x, const int32_t y, const char* text, const uint32_t color = 0x00000000);

        protected:
            void init();
            void deinit();

        private:
            uint32_t *_fb;
            uint32_t _fbsize;
            uint32_t _llength;
            uint32_t _xres;
            uint32_t _yres;
            uint32_t _bpp;

            const Font* _font;
    };
}

#endif // LCD_H
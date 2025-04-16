#ifndef COLOR_H
#define COLOR_H

#include <cstdint>
#include "Interval.h"
#include <string> 

namespace ev3fast
{
    class Color
    {
        private:
            Interval _red;
            Interval _green;
            Interval _blue;
            
        public:
            Color(const Interval red, const Interval green, const Interval blue);
            Color(const int red, const int green, const int blue, const int offset = 0);
            Color(const int red_start, const int red_end, const int green_start, const int green_end, const int blue_start, const int blue_end);

            inline bool is_color(const int red, const int green, const int blue) const
            {
                return _red.contains(red) && _green.contains(green) && _blue.contains(blue);
            }
            inline bool is_color(const Interval red, const Interval green, const Interval blue)
            {
                return _red.contains(red) && _green.contains(green) && _blue.contains(blue);
            }
            inline bool is_color(int16_t *rgb) const
            {
                return _red.contains(rgb[0]) && _green.contains(rgb[1]) && _blue.contains(rgb[2]);
            }
            inline bool is_color(Color color)
            {
                return color.is_color(_red, _green, _blue);
            }
            void set_color(const int red, const int green, const int blue, const int offset);
            std::string ToString() const;

            static Color Red;
            static Color Blue;
            static Color Green;
            static Color Grey;
            static Color White;
            static Color Black;
            static Color Cyan;
            static Color Orange;

    };
}

#endif //COLOR_H
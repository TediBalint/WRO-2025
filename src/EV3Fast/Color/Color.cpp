#include "Color.h"

namespace ev3fast
{
    Color::Color(const Interval red, const Interval green, const Interval blue)
    : _red(red), _green(green), _blue(blue)
    {
    }
    Color::Color(const int red, const int green, const int blue, const int offset)
    : _red(red - offset, red + offset), _green(green - offset, green + offset), _blue(blue - offset, blue + offset)
    {
    }
    Color::Color(const int red_start, const int red_end, const int green_start, const int green_end, const int blue_start, const int blue_end)
    : _red(red_start, red_end), _green(green_start, green_end), _blue(blue_start, blue_end)
    {
    }
    void Color::set_color(const int red, const int green, const int blue, const int offset)
    {
        _red.set_interval(red - offset, red + offset);
        _green.set_interval(green - offset, green + offset);
        _blue.set_interval(blue - offset, blue + offset);
    }
    std::string Color::ToString() const
    {
        return "R: " + _red.ToString() + " G:  " + _green.ToString() + " B: " + _blue.ToString();
    }
    Color Color::Red(255, 0, 0, 80);
    Color Color::Blue(0, 0,255, 50);
    Color Color::Green(0, 255, 0, 50);
    Color Color::Grey(128, 128, 128, 20);
    Color Color::White(255, 255, 255, 40);
    Color Color::Black(0,0,0, 100);
    Color Color::Orange(55, 60, 60, 30);
    Color Color::Cyan(0, 255, 255, 30);
}
#include "Font.h"
#include "small_font.xbm"
#include "normal_font.xbm"
#include "large_font.xbm"

namespace ev3fast
{
    Font::Font(const char *font_bits, const int letter_width, const int letter_height, const int res) :
    _font(font_bits),
    _letter_width(letter_width),
    _letter_height(letter_height),
    _res(res)
    {
    }

    Font Font::Large{large_font_bits, 16, 16, 32};
    Font Font::Normal(normal_font_bits, 8, 9);
    Font Font::Small(small_font_bits, 8, 8);
}
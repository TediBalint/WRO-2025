#ifndef FONT_H
#define FONT_H 

namespace ev3fast
{
    class Font
    {
        public:
            Font(const char* font_bits, const int letter_width, const int letter_height, const int res = 16);
            
            const int _letter_width;
            const int _letter_height;
            const int _res; // dont know what this is

            inline bool get_pixel(int x, int y) const
            {
                return (_font[(x >> 3) + (y * _res)] & (1 << (x & 7))) >> (x & 7);
            }

            static Font Large;
            static Font Normal;
            static Font Small;

        private:
            const char* _font;
    };
}

#endif // !FONT_H

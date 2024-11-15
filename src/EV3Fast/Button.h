#ifndef BUTTON_H
#define BUTTON_H

#include <vector>       
#include <memory>        
#include <functional> 

namespace ev3fast
{
    class Button
    {
        public:
            Button(int bit);

            bool pressed() const;

            std::function<void(bool)> onclick;

            bool process();

            static Button back;
            static Button left;
            static Button right;
            static Button up;
            static Button down;
            static Button enter;

            static bool process_all();

            inline static void ButtonPress()
            {
                while (!enter.pressed())
                {
                }
            }

        private:
            int _bit;
            bool _state = false;
            std::vector<unsigned long> _buf;

            struct file_descriptor {
                int _fd;

                file_descriptor(const char *path, int flags);
                ~file_descriptor();
                operator int() { return _fd; }
            };

            std::shared_ptr<file_descriptor> _fd;
    };
}

#endif // BUTTON_H

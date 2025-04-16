#ifndef INTERVAL_H
#define INTERVAL_H

#include <string>

namespace ev3fast
{
    class Interval
    {
        
        private:
            int _start;
            int _end;

        public:
            Interval(const int start, const int end);
            void set_interval(const int start, const int end);
            inline bool contains(const int num) const
            {
                return num > _start && num < _end;
            }
            inline bool contains(const Interval other)
            {
                return other.contains(_start) || other.contains(_end);
            }
            std::string ToString() const;
    };
}

#endif //INTERVAL_H
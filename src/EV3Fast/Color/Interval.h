#ifndef INTERVAL_H
#define INTERVAL_H

namespace ev3fast
{
    class Interval
    {
        
        private:
            const int _start;
            const int _end;

        public:
            Interval(const int start, const int end);
            inline bool contains(const int num) const
            {
                return num > _start && num < _end;
            }
    };
}

#endif //INTERVAL_H
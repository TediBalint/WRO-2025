#ifndef RANDOM_H
#define RANDOM_H

#include <random>

namespace MathFunctions
{
    class Random
    {
        public:
            Random();
            static Random& GetInstance();
            int GetInt(const int start, const int end) const;
            double GetDouble(const double start, const double end) const;
        
        private:
            std::random_device _rd;
            mutable std::mt19937 _gen;

            static Random _instance;


    };
}

#endif // RANDOM_H

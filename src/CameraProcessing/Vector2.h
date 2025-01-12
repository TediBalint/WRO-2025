#ifndef VECTOR2_H
#define VECTOR2_H

#include <utility>

namespace CameraProcessing
{
    class Vector2
    {
        public:
            Vector2(const double x, const double y);
            Vector2(const double x);
            Vector2(const std::pair<const double, const double> pair);
            
            Vector2 Abs() const;
            void Add(const Vector2 v2);
            void Add(const double x, const double y);

            double ACos() const;
            double ASin() const;
            double ATan() const;
            double Length() const;


            double X;
            double Y;

            static Vector2 One;
            static Vector2 UnitX;
            static Vector2 UnitY;

            
        private:
    }
}

#endif // VECTOR2_H
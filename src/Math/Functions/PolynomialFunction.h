#ifndef BINOMIALFUNCTION_H
#define BINOMIALFUNCTION_H

#include <map>
#include "CachedFunction.h"

namespace MathFunctions
{
    class PolynomialFunction : public CachedFunction
    {
        public:
            static std::map<int, double> _DEFAULT_ACCEL_POINTS;

            PolynomialFunction(std::map<int, double> coefficients);
            void AddCoefficient(const int power, const double coefficient);
            static PolynomialFunction LagrangeInterpolation(std::map<int, double> points);
            std::string toString() const;
        private:
            std::map<int, double> _coefficients;
            static std::map<int ,double> multiply_polynomials(const std::map<int, double>& p1, const std::map<int, double>& p2);

            constexpr static int _CACHE_SIZE = 500;

    };
}



#endif // BINOMIALFUNCTION_H
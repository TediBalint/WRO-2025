#include "PolynomialFunction.h"
#include <cmath>
#include <sstream>
#include <iomanip>
#include <utility>
#include <cstring>

namespace MathFunctions
{
    std::map<int, double> PolynomialFunction::_DEFAULT_ACCEL_POINTS = 
    {
        {0, 60.0},
        {10, 80.0},
        {20, 115.0},
        {30, 160},
        {40, 230},
        {100, 650},
        {160, 1000}
    };

    PolynomialFunction::PolynomialFunction(std::map<int, double> coefficients)
    : CachedFunction(1500, [this](double x) 
    {
        double sum = 0;
        for(const std::pair<int, double>& p: this->_coefficients)
        {
            sum += p.second * std::pow(x, static_cast<double>(p.first));
        }
        return sum;
    },
    [](double x) {return x;}, false),       // inverse doesnt work yet
    _coefficients(coefficients)
    {
        fprintf(stderr, "func: %s\n", toString().c_str());
        cache_func(_CACHE_SIZE);
    }
    void PolynomialFunction::AddCoefficient(const int power, const double coefficient)
    {
        _coefficients[power] += coefficient;
    }
    PolynomialFunction PolynomialFunction::LagrangeInterpolation(std::map<int, double> points)
    {
        std::map<int, double> resultCoefficients;

        for (const std::pair<int, double>& point1 : points)
        {
            std::map<int, double> L_coefficients({{{0, 1}}});

            for (const std::pair<int, double>& point2 : points)
            {
                if (point2.first != point1.first) 
                {
                    
                    double factor = 1.0 / (point1.first - point2.first);
                    std::map<int, double> L_term({{0, -point2.first * factor}, {1, factor}});

                    L_coefficients = multiply_polynomials(L_coefficients, L_term);
                    
                }
            }

            for (const std::pair<int, double>& sum_pair : L_coefficients)
            {
                resultCoefficients[sum_pair.first] += point1.second * sum_pair.second;
            }
        }

        return PolynomialFunction(resultCoefficients);
    }
    std::string PolynomialFunction::toString() const
    {
        if (_coefficients.empty()) 
        {
            return "0";
        }

        std::ostringstream os;
        bool isFirstTerm = true;

        // Iterate over the coefficients in descending order of power
        for (auto it = _coefficients.rbegin(); it != _coefficients.rend(); ++it) {
            int power = it->first;
            double coefficient = it->second;

            // Skip zero coefficients
            if (coefficient == 0) {
                continue;
            }

            // Add "+" or "-" for non-first terms
            if (!isFirstTerm) {
                os << (coefficient > 0 ? " + " : " - ");
            } else {
                // For the first term, just handle the sign directly
                if (coefficient < 0) {
                    os << "-";
                }
                isFirstTerm = false;
            }

            // Handle absolute value for coefficients
            double absCoefficient = std::abs(coefficient);

            // Format the coefficient
            if (absCoefficient != 1 || power == 0) {
                os << std::setprecision(2) << absCoefficient; // Adjust precision as needed
            }

            // Append variable and exponent if needed
            if (power != 0) {
                os << "x";
                if (power != 1) {
                    os << "^" << power;
                }
            }
        }

        return os.str();
        
    }
    std::map<int, double> PolynomialFunction::multiply_polynomials(const std::map<int, double> &polynom1, const std::map<int, double> &polynom2)
    {
        std::map<int, double> result;
        for (const std::pair<int, double>& pair1: polynom1)
        {
            for (const std::pair<int, double>& pair2: polynom2)
            {
                result[pair1.first + pair2.first] += pair1.second * pair2.second;
            }
        }
        return result;
    }
}
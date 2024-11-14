#ifndef FUNCTIONHOLDER_H
#define FUNCTIONHOLDER_H

#include <functional>

namespace MathFunctions
{
    class FunctionHolder 
    {
        public:
            FunctionHolder(const std::function<double(double)>& f, const std::function<double(double)>& inv);
            virtual ~FunctionHolder() = default;
            virtual inline double Func(double x) const
            {
                return _func(x);
            }
            inline double Inverse(double x) const
            {
                return _inverse(x);
            }

        protected:
            const std::function<double(double)> _func;
        private:
            const std::function<double(double)> _inverse;
    };
}

#endif // FUNCTIONHOLDER_H
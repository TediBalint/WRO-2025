#ifndef FUNCTIONHOLDERWRAPPER_H
#define FUNCTIONHOLDERWRAPPER_H

#include <memory>
#include "FunctionHolder.h"

namespace MathFunctions
{
    class FunctionHolderWrapper
    {
        public:
            template <typename T, typename = typename std::enable_if<std::is_base_of<FunctionHolder, T>::value>::type>
            FunctionHolderWrapper(T&& function_holder);
        
            FunctionHolderWrapper(const FunctionHolder& function_holder);
            const FunctionHolder& Get() const;
            
        private:
            const FunctionHolder* function_holder_;
            bool owns_instance_ = true;                        
            std::unique_ptr<FunctionHolder> owned_instance_;
    };
}

#endif // FUNCTIONHOLDERWRAPPER_H
#include "FunctionHolderWrapper.h"
#include <utility>

namespace MathFunctions
{
    FunctionHolderWrapper::FunctionHolderWrapper(const FunctionHolder& function_holder)
    : function_holder_(&function_holder), owns_instance_(false) {}
    const FunctionHolder& FunctionHolderWrapper::Get() const 
    {
        return *function_holder_;
    }
}

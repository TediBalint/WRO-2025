#include "FunctionHolderWrapper.h"
#include <utility>

namespace MathFunctions
{
    template <typename T, typename>
    FunctionHolderWrapper::FunctionHolderWrapper(T&& function_holder)
    : function_holder_(nullptr), owned_instance_(std::make_unique<T>(std::forward<T>(function_holder)))
    {
        function_holder_ = owned_instance_.get();
    }
    FunctionHolderWrapper::FunctionHolderWrapper(const FunctionHolder& function_holder)
    : function_holder_(&function_holder), owns_instance_(false) {}
    const FunctionHolder& FunctionHolderWrapper::Get() const 
    {
        return *function_holder_;
    }
}

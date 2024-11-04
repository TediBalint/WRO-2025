namespace MathFunctions
{
    class CachedFunction : public FunctionHolder
    {
        public:
            CachedFunction(const int cache_size, const std::function<double(double)>& f,const std::function<double(double)>& inv);

            virtual inline double Func(double x) const override
            {
                if(x >= 0)
                {
                    return _func_cache[static_cast<int>(x)].first;
                }
                else
                {
                    return _func_cache[static_cast<int>(-x)].second;
                }
            }

            static const CachedFunction SIN;
            static const CachedFunction COS; 

        private:
            std::vector<std::pair<double, double>> _func_cache;
            void cache_func(const int cache_size);
            
    };
}
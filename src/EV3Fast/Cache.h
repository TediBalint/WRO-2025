#ifndef CACHE_H
#define CACHE_H

#include <string>   
#include <vector>   
#include <utility>
  
namespace ev3fast
{
    class Cache
    {
        public:
            static const std::string CACHE_DIR_BASE;
            static void make_int_char_cache_table(const int size);

            static inline const char* get_cached_char(const int value)
            {
                if(value >= 0)
                {
                    return int_to_char_table[value].first;
                }
                else
                {
                    return int_to_char_table[-value].second;
                }
            }
        private:
            static std::vector<std::pair<const char*, const char*>> int_to_char_table;

    };

}

#endif // CACHE_H

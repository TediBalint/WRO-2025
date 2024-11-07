#include "Cache.h"
#include <string>
#include <vector>        
#include <utility>       
#include <cstdio>        

namespace ev3fast
{
    const std::string Cache::CACHE_DIR_BASE = "Cache_Values";
    std::vector<std::pair<const char*, const char*>> Cache::int_to_char_table; // around 39 kb

    void Cache::make_int_char_cache_table(const int size)
    {
        const char* zero = "0";
        int_to_char_table.emplace_back(zero, zero);
        for (int j = 1; j < size; j++)
        {
            char* buff1 = new char[4];
            char* buff2 = new char[5];
            sprintf(buff1, "%d", j);
            sprintf(buff2, "%d", -j);
            int_to_char_table.emplace_back(buff1, buff2);
        }
    }
}
#include "Funcs.h"
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <cstring>
#include <cctype>
#include <thread>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <cmath>
#include <unistd.h>

namespace ev3fast
{
    #pragma region Other Funcs
    std::string rstrip(const std::string& str) 
    {
        auto end = str.find_last_not_of(" \t\n\r\f\v");
        if (end == std::string::npos) 
        {
            return "";
        }
        return str.substr(0, end + 1);
    }
    char* rstrip(const char * str)
    {
        size_t end = strlen(str); - 1;
        while (end >= 0 && isspace(static_cast<unsigned char>(str[end]))) 
        {
            if (end == 0) break; 
            --end;
        }
        char* new_str = new char[end + 2];
        strncpy(new_str, str, end + 1);
        new_str[end + 1] = '\0';  

        return new_str;
    }
    std::vector<std::string> split(const std::string &s, char delimiter) 
    {
        std::vector<std::string> tokens;
        std::string token;
        std::istringstream tokenStream(s);
        while (std::getline(tokenStream, token, delimiter)) {
            tokens.push_back(token);
        }
        return tokens;
    }
    std::string join(const std::vector<int>& vec, const std::string& delimiter) 
    {
        std::ostringstream oss;
        for (size_t i = 0; i < vec.size(); ++i) {
            oss << vec[i];
            if (i != vec.size() - 1) {
                oss << delimiter;
            }
        }
        return oss.str();
    }
    std::string get_file_content(const std::string &filePath)
    {
        std::ifstream _stream(filePath);
        std::stringstream buffer;
        buffer << _stream.rdbuf();
        std::string file_content = buffer.str();
        return file_content;
    }
    void sleep(const int time) 
    {
        usleep(time * 1000000);
    } 
    void sleep(const double time) 
    {
        usleep(time * 1000000);
    } 
    std::string get_memory_usage() 
    {
        std::ifstream procStatus("/proc/self/status");
        std::string line;
        while (std::getline(procStatus, line)) 
        {

            if (line.compare(0, 6, "VmRSS:") == 0) 
            {
                return line;
            }
        }
    }
    std::string get_total_memory() 
    {
        std::ifstream memInfo("/proc/meminfo");
        std::string line;
        
        while (std::getline(memInfo, line)) {
            if (line.compare(0, 9, "MemTotal:") == 0) 
            {
                return line;
            }
        }
    }
    void print_memory_info()
    {
        fprintf(stderr, "%s\n%s\n", get_memory_usage().c_str(), get_total_memory().c_str());
    }
    std::string get_cpu_info()
    {
        std::ifstream cpuInfoFile("/proc/cpuinfo");
        std::stringstream cpuInfoStream;
        cpuInfoStream << cpuInfoFile.rdbuf(); 
        return cpuInfoStream.str();
    }
    int fast_atoi( const char * str )
    {
        
        int sign = 1;
        if (*str == '-')
        {
            sign = -1;
            *str++;
        }

        int val = 0;
        while( *str ) {
            if(*str == '\n' || *str == ' ') 
            {
                return val * sign;
            }
            val = val*10 + (*str++ - '0');
        }
        return val * sign;
    }

    // bool is_numeric(const std::string &str)
    // {
    //     return !str.empty() && std::all_of(str.begin(), str.end(), ::isdigit);
    // }
    bool is_numeric(const std::string &str)
    {
        if (str.empty())
            return false;

        try
        {
            std::size_t pos;
            double value = std::stod(str, &pos);  // Convert string to double
            return pos == str.size() && (!std::isnan(value));  // Check if the entire string was used
        }
        catch (const std::invalid_argument&) 
        {
            return false;  // Conversion failed
        }
        catch (const std::out_of_range&) 
        {
            return false;  // Number out of range
        }
    }
}
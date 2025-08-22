#ifndef EV3FAST_H
#define EV3FAST_H

#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <chrono>
#include <thread>
#include <cctype>
#include <cstring>

namespace ev3fast
{
    constexpr int CACHE_SIZE = 10000;
    constexpr char INPUT_1[]  = "ev3-ports:in1";  // Sensor port 1
    constexpr char INPUT_2[]  = "ev3-ports:in2";  // Sensor port 2
    constexpr char INPUT_3[]  = "ev3-ports:in3";  // Sensor port 3
    constexpr char INPUT_4[]  = "ev3-ports:in4";  // Sensor port 4

    constexpr char OUTPUT_A[] = "ev3-ports:outA"; // Motor port A
    constexpr char OUTPUT_B[] = "ev3-ports:outB"; // Motor port B
    constexpr char OUTPUT_C[] = "ev3-ports:outC"; // Motor port C
    constexpr char OUTPUT_D[] = "ev3-ports:outD"; // Motor port D

    constexpr int CAMERA_1 = 1;
    constexpr int CAMERA_2 = 1;
    constexpr int CAMERA_3 = 1;
    constexpr int CAMERA_4 = 1;

    std::string rstrip(const std::string& str);
    char* rstrip(const char* str);
    std::vector<std::string> split(const std::string &s, char delimiter);
    std::string join(const std::vector<int>& vec, const std::string& delimiter);
    std::string get_file_content(const std::string& filePath);
    void sleep(const double time);
    void sleep(const int time);
    std::string get_memory_usage();
    std::string get_total_memory();
    void print_memory_info();
    std::string get_cpu_info();
    int fast_atoi( const char * str );
    bool is_numeric(const std::string& str);
}

#endif // EV3FAST_H

#include <unistd.h>
#include <cstdio>
#include <ostream>
#include "ev3fast.h"

using namespace std;
using namespace ev3fast;

main()
{
    ColorSensor sensor(INPUT_1);
    sensor.ensure_mode(ColorSensor::MODE_RGB_RAW);
    sensor.get_color_value();
    // Stopwatch sw;
    
    // sw.start();
    // int i = 0;
    // sensor.ensure_mode(ColorSensor::MODE_RGB_RAW);
    // sensor.get_color();
    // while (sw.elapsedSeconds() < 5)
    // {
    //     i++;
    //     // const int16_t* rgb = sensor.get_rgb();
    //     // fprintf(stderr, "Red:  %d Green:  %d Blue:  %d\n", rgb[0], rgb[1], rgb[2]);

    //     // std::string color = sensor.get_color_name();
    //     fprintf(stderr, "color: %s\n", sensor.get_color_name().c_str());
    // }
    // fprintf(stderr, "Runs in 5 sec: %d", i);
    // fprintf(stderr, "Runs per sec sec: %d", i / 5);
    // sleep(1.5);
   
    
    return 0;
}

#include <unistd.h>
#include <cstdio>
#include <ostream>
#include "ev3fast.h"
#include <random>

using namespace std;
using namespace ev3fast;

main()
{
    
    Cache::make_int_char_cache_table(CACHE_SIZE);
    MediumMotor left_motor(OUTPUT_C);
    GyroSensor gyro(INPUT_4);
    ColorSensor colorsensor1(INPUT_1);
    Stopwatch sw;
    fprintf(stderr, "%d\n", left_motor.get_position_angle());
    int secs = 10;
    int i = 0;

    // random_device rd;
    // mt19937 gen(rd());
    // uniform_int_distribution<> distr(1, 100);
    
    
    sw.start();
    while (sw.elapsedSeconds() < secs)
    {
        // ();
        i++;
    }
    // fprintf(stderr, "Motor Loop ran %d times / second\n", i / secs);
    // i = 0;
    // sw.stop();
    // sw.reset();
    // sw.start();
    // while (sw.elapsedSeconds() < secs)
    // {
    //     fprintf(stderr, "%d\n", gyro.get_angle());
    //     // gyro.get_angle();
    //     i++;
    // }
    fprintf(stderr, "Gyro Loop ran %d times / second\n", i / secs);    

    // i = 0;
    // colorsensor1.ensure_mode(ColorSensor::MODE_COL_REFLECT);
    // sw.stop();
    // sw.reset();
    // sw.start();
    // while (sw.elapsedSeconds() < secs)
    // {
    //     colorsensor1.get_color_value();
    //     i++;
    // }
    // fprintf(stderr, "ColorSensor Loop ran %d times / second\n", i / secs);

    return 0;
}

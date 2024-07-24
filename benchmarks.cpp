#include <unistd.h>
#include <cstdio>
#include <ostream>
#include "ev3fast.h"

using namespace std;
using namespace ev3fast;

main()
{
    MediumMotor left_motor(OUTPUT_C);
    GyroSensor gyro(INPUT_4);
    ColorSensor colorsensor1(INPUT_1);
    Stopwatch sw;

    sw.start();
    int secs = 5;
    int i = 0;
    while (sw.elapsedSeconds() < secs)
    {
        int j = left_motor.get_position_angle();
        i++;
    }
    fprintf(stderr, "Motor Loop ran %d times / second\n", i / secs);
    i = 0;
    sw.stop();
    sw.reset();
    sw.start();
    while (sw.elapsedSeconds() < secs)
    {
        gyro.get_angle();
        i++;
    }
    fprintf(stderr, "Gyro Loop ran %d times / second\n", i / secs);    
    i = 0;
    colorsensor1.ensure_mode(ColorSensor::MODE_COL_REFLECT);
    sw.stop();
    sw.reset();
    sw.start();
    while (sw.elapsedSeconds() < secs)
    {
        colorsensor1.get_color_value();
        i++;
    }
    fprintf(stderr, "ColorSensor Loop ran %d times / second\n", i / secs);

    return 0;
}

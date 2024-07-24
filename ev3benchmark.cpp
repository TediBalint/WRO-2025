#include <unistd.h>
#include <cstdio>
#include <ostream>
// #include "ev3dev.h"
#include "ev3fast.h"

using namespace std;
using namespace ev3fast;

main()
{
    MediumMotor left_motor(OUTPUT_C);
    // medium_motor left_motor(OUTPUT_C);
    GyroSensor gyro(INPUT_4);
    // gyro_sensor gyro(INPUT_4);

    // left_motor.set_position_angle(1000);
    // left_motor.get_position_angle();
    Stopwatch sw;
    sw.start();
    int secs = 5;
    int i = 0;
    left_motor.set_position_angle(5);
    fprintf(stderr, "angle: %d\n", left_motor.get_position_angle());
    while (sw.elapsedSeconds() < secs)
    {
        left_motor.get_position_angle();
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
    
    

    return 0;
}

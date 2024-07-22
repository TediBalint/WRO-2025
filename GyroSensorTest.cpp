#include <unistd.h>
#include <cstdio>
#include <ostream>
#include "ev3fast.h"

using namespace std;
using namespace ev3fast;

main()
{
    GyroSensor sensor(INPUT_4);
    Stopwatch sw;
    sensor.calibrate_angle();
    sw.start();
    int i = 0;
    while (sw.elapsedSeconds() < 50)
    {
        i++;
        fprintf(stderr, "Val: %d\n", sensor.get_angle());
    }
    fprintf(stderr, "Runs in 5 sec: %d", i);
    fprintf(stderr, "Runs per sec sec: %d", i / 50);
    sleep(1.5);
   
    
    return 0;
}

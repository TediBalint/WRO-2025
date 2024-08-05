#include <unistd.h>
#include <cstdio>
#include <ostream>
#include "ev3fast.h"
#include "robot.h"

using namespace std;
using namespace ev3fast;
using namespace Robot;

main()
{
    Cache::make_int_char_cache_table(10000);
    MediumMotor leftMotor(OUTPUT_C);
    MediumMotor rightMotor(OUTPUT_B);
    rightMotor.set_polarity(MediumMotor::POLARITY_INVERSED);
    
    // leftMotor.set_speed_sp(100).run_forever();
    // rightMotor.set_speed_sp(100).run_forever();

    leftMotor.set_position_angle(0);
    rightMotor.set_position_angle(0);

    Stopwatch sw;
    const int secs = 10;
    sw.start();
    int i = 0;
    while (sw.elapsedSeconds() < secs)
    {
        i++;
        leftMotor.set_speed_sp(100);
    }

    // leftMotor.stop(Motor::STOP_ACTION_BRAKE);
    // rightMotor.stop(Motor::STOP_ACTION_BRAKE);
    fprintf(stderr, "runs per sec: : %d\n", i / secs);

    // with acceleration 24.445
    // 24.640001cm 100speed  5sec  cm/sec/speed: 0,04928
    // 195.751115cm 800speed 5 sec cm/sec/speed: 0,04893777875

    return 0;
}
void WaitUntilMovingTest()
{
    MoveMotors move_motors(OUTPUT_B, OUTPUT_C);
    move_motors.SetStopAction(MediumMotor::STOP_ACTION_COAST);
    move_motors.RunBothMotors(1000,1000);
    sleep(0.5);
    move_motors.StopBothMotors();
    move_motors.waitUntilNotMoving2();
    fprintf(stderr, "left: %d\nright: %d\n", move_motors.leftMotor.get_speed(), move_motors.rightMotor.get_speed());
    move_motors.RunBothMotors(1000,1000);
    sleep(0.5);
    move_motors.StopBothMotors();
}

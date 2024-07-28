#include <unistd.h>
#include <cstdio>
#include <ostream>
#include "ev3fast.h"
#include "robot.h"
#include <cmath>

using namespace std;
using namespace ev3fast;
using namespace Robot;



void PositionPerGyroAngleSim();
void GyroPredictionTest();
void GyroPredictionTest2();
void MotorUpdateTest();

main()
{
    constexpr int CACHE_SIZE = 10000;
    Cache::make_int_char_cache_table(CACHE_SIZE);
    // GyroPredictionTest();
    GyroPredictionTest2();
    return 0;
}

void PositionPerGyroAngleSim()
{
    MoveMotors move_motors(OUTPUT_C, OUTPUT_B);
    GyroSensor sensor(INPUT_4);

    int sum = 0;
    int tries = 10;
    for (int j = 0; j < tries; j++)
    {
        for (int i = 10; i < 100; i++)
        {
            int _positin_diff;
            move_motors.TurnAnglesLeft(i, 50);
            sleep(0.5);
            int gyro_angle = sensor.get_angle();
            fprintf(stderr, "%d\n", gyro_angle);
            if(abs(gyro_angle) == 1)
            {
                _positin_diff = move_motors.GetPositionDiff();
                sum += _positin_diff;
                fprintf(stderr, "%d. _position_diff was: %d\n", j, _positin_diff);
            }
            
            sensor.calibrate_angle();  
            move_motors.ResetPosition();    
        }
    }
    fprintf(stderr, "the avrage motor position per gyro_angle is: %f", static_cast<double>(sum) / tries);      
}
void MotorUpdateTest()
{
    MoveMotors move_motors(OUTPUT_C, OUTPUT_B);
    move_motors.RunBothMotors(-1000,1000);
    while (true)
    {
        fprintf(stderr, "%d\n", move_motors.leftMotor.get_position_angle());
    }
    

}

void GyroPredictionTest2()
{
    MoveMotors move_motors(OUTPUT_C, OUTPUT_B);
    GyroSensor sensor(INPUT_4);
    Stopwatch sw;

    sensor.calibrate_angle();
    sw.start();
    int secs = 5;
    int last_gyro_angle = 0;
    double actual_angle = 0;

    double last_tick_count = 20.0;
    double tick_count = 0.0;

    int run_count = 0;

    move_motors.RunBothMotors(-1000,1000);
    while (sw.elapsedSeconds() < secs)
    {
        tick_count++;
        run_count++;
        int gyro_angle = sensor.get_angle();

        if(last_gyro_angle != gyro_angle)
        {
            actual_angle = gyro_angle;
            last_tick_count = tick_count;
            tick_count = 0.0;

        }
        else
        {
            actual_angle = gyro_angle + tick_count / last_tick_count * Cache::get_angle_diff_for_speed_diff(move_motors.GetSpeedDiff());
        }
        last_gyro_angle = gyro_angle;
        fprintf(stderr, "%f\n", actual_angle);
    }
    fprintf(stderr, "\nRuns per sec sec: %d", run_count / secs);
    sleep(1.5);
}

void GyroPredictionTest()
{
    MoveMotors move_motors(OUTPUT_C, OUTPUT_B);
    GyroSensor sensor(INPUT_4);
    Stopwatch sw;
    sensor.calibrate_angle();
    sw.start();
    int secs = 5;
    int last_gyro_angle = 0;
    int last_position_diff = move_motors.GetPositionDiff();
    double actual_angle = 0;
    int i = 0;
    const double POSITION_PER_GYRO_ANGLE = 33.0;

    move_motors.RunBothMotors(-1000,1000);
    while (sw.elapsedSeconds() < secs)
    {
        i++;
        int gyro_angle = sensor.get_angle();
        int position_diff = move_motors.GetPositionDiff();
        if(last_gyro_angle != gyro_angle)
        {
            actual_angle = gyro_angle;
            last_position_diff = position_diff;
        }
        else
        {
            actual_angle = gyro_angle + (abs(last_position_diff) - abs(position_diff)) / POSITION_PER_GYRO_ANGLE;
        }
        last_gyro_angle = gyro_angle;
        fprintf(stderr, "%f\n", actual_angle);
    }
    fprintf(stderr, "\nRuns per sec sec: %d", i / secs);
    sleep(1.5);
}
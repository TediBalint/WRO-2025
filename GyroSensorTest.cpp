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
void SpeedPerGyroAngleSim();

main()
{
    constexpr int CACHE_SIZE = 10000;
    Cache::make_int_char_cache_table(CACHE_SIZE);
    Debugger debugger;
    debugger.DebugText("text");
    debugger.DebugText("more text");
    debugger.DisplayText("sadjasdjasodjasidioasjdasidjasodiasodjasdijasodoasdsa");
    
    return 0;
}

void PositionPerGyroAngleSim()
{
    MoveMotors move_motors(OUTPUT_B, OUTPUT_C);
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
            int gyro_angle = sensor.get_angle_raw();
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
    MoveMotors move_motors(OUTPUT_B, OUTPUT_C);
    move_motors.leftMotor.set_speed_sp(-300).run_forever();
    while (true)
    {
        fprintf(stderr, "%d\n", move_motors.leftMotor.get_position_angle());
    }
    

}


void SpeedPerGyroAngleSim()
{
    Debugger::EnsureDir(Cache::CACHE_DIR_BASE);
    Debugger debugger(Cache::CACHE_DIR_BASE + "/" + Cache::ANLGE_SPEED_DIFF_FILE_NAME);
    
    MoveMotors move_motors(OUTPUT_B, OUTPUT_C);
    move_motors.SetStopAction(MediumMotor::STOP_ACTION_COAST);

    GyroSensor gyro(INPUT_4);
    
    Stopwatch sw;
    double measure_time = 0.5; 
    
    // 1200 folott nagyon inkonzisztens a motor
    for (int i = 0; i <= 1200; i+= 5)
    {
        fprintf(stderr, "%d\n", i);
        if(i < 200)
        {
            debugger.CacheText("0.0;" + to_string(PowerSupply::battery.get_measured_volts()) + "\n");
        }
        else
        {
            if(i % 100 == 0)    
            {
                fprintf(stderr, "Debugged: %s\n", debugger.DebugCachedText().c_str());
            }
            // if(i > 1200) measure_time = 0.1;
            // else if(i > 1000) measure_time = 0.2;
            // else if(i > 800) measure_time = 0.3; 
            move_motors.RunBothMotors(-i, i);
            move_motors.SleepUntilAbsSpeed(i);

            int last_gyro_angle = gyro.get_angle_raw();
            int gyro_angle = gyro.get_angle_raw();

            int count = 0;
            double sum = 0.0;

            sw.reset();
            sw.start();
            while (sw.elapsedSeconds() < measure_time)
            {
                gyro_angle = gyro.get_angle_raw();
                if(gyro_angle == last_gyro_angle)
                {
                    continue;
                }
                else
                {
                    int diff = abs(last_gyro_angle - gyro_angle);
                    sum += diff;
                    count++;
                }

                last_gyro_angle = gyro_angle;
            }
            sw.stop();

            string debug_text = to_string(sum/count) + ";" + to_string(PowerSupply::battery.get_measured_volts()) + "\n";
            debugger.CacheText(debug_text);

        }
    }   
    move_motors.StopBothMotors();
    // sleep(30);
    
    
}
void GyroPredictionTest2()
{
    MoveMotors move_motors(OUTPUT_B, OUTPUT_C);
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
        int gyro_angle = sensor.get_angle_raw();

        if(last_gyro_angle != gyro_angle)
        {
            actual_angle = gyro_angle;
            last_tick_count = tick_count;
            tick_count = 0.0;

        }
        else
        {
            actual_angle = gyro_angle + tick_count / last_tick_count * Cache::get_angle_speed_diff(move_motors.GetSpeedDiff());
        }
        last_gyro_angle = gyro_angle;
        fprintf(stderr, "%f\n", actual_angle);
    }
    fprintf(stderr, "\nRuns per sec sec: %d", run_count / secs);
    sleep(1.5);
}

void GyroPredictionTest()
{
    MoveMotors move_motors(OUTPUT_B, OUTPUT_C);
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
        int gyro_angle = sensor.get_angle_raw();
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
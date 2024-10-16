#include <unistd.h>
#include <cstdio>
#include <iostream>
#include <ostream>
#include <chrono>
#include <cmath>
#include <random>
#include "../ev3fast.h"
#include "../robot.h"
#include "../movements.h"




using namespace std;
using namespace ev3fast;
using namespace robot;

class Test
{
    public:
        Test()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D, INPUT_2, INPUT_1, INPUT_4)
        {
        }

        void GyroTest()
        {
            int i = 0;
            while (robot.sw.elapsedSeconds() < 10)
            {
                fprintf(stderr, "angle: %d\n", robot.gyroSensor.get_angle());
                i++;
            }
            fprintf(stderr, "\n%d\n",i / 3);
            fprintf(stderr, "format: %s mode: %s\n" ,robot.gyroSensor.get_bin_data_format().c_str(), robot.gyroSensor.get_mode().c_str());    
        }
        void Forward_EZ()
        {
            for (int i = 0; i < 5; i++)
            {
                robot.SetRamp(750,450);
                robot.RunBothMotors(1000,1000);
                sleep(1);
                robot.RunBothMotors(0,0);
                robot.waitUntilNotMoving2();
                robot.StopBothMotors(MediumMotor::STOP_ACTION_COAST);
                sleep(0.5);
                robot.RunBothMotors(-1000,-1000);
                sleep(1);
                robot.RunBothMotors(0,0);
                robot.waitUntilNotMoving2();
                robot.StopBothMotors(MediumMotor::STOP_ACTION_COAST);   
            }
        }
        void MotorTests()
        {
            Cache::make_int_char_cache_table(10000);

            int left_ramp_up = 500;
            int left_ramp_down = 500;
            int right_ramp_up = 500;
            int right_ramp_down = 500;

            for (int i = 0; i < 100; i++)
            {
                int sign = 1;
                if(i % 2 == 1)
                {
                    sign = -1;
                }
                robot.SetRamp(left_ramp_up, right_ramp_up, left_ramp_down, right_ramp_down);

                // left first: left_ramp_up: 531	right_ramp_up: 519	left_ramp_down: 528	right_ramp_down: 522
                // right first: left_ramp_up: 531	right_ramp_up: 519	left_ramp_down: 532	right_ramp_down: 518

                robot.SetStopAction(MediumMotor::STOP_ACTION_COAST);
                robot.RunBothMotors(sign * 1000, sign * 1000);

                int left_speed, right_speed;
                do
                {
                    left_speed = abs(robot.leftMotor.get_speed());
                    right_speed = abs(robot.rightMotor.get_speed());
                } while (left_speed < 1000 && right_speed < 1000);

                int accelerate_error = left_speed - right_speed;
                if(left_speed > right_speed)
                {
                    left_ramp_up += 1;
                }
                else
                {
                    right_ramp_up += 1;
                }
                robot.PrintMotorSpeedInfo();

                robot.StopBothMotors();
                while (left_speed > 0 && right_speed > 0)
                {
                    left_speed = abs(robot.leftMotor.get_speed());
                    right_speed = abs(robot.rightMotor.get_speed());
                }
                int slow_down_error = left_speed - right_speed;
                if(left_speed > right_speed)
                {
                    right_ramp_down += 1;
                }
                else
                {
                    left_ramp_down += 1;
                }
                robot.PrintMotorSpeedInfo();
                fprintf(stderr, "accelerate_error: %d\tslow_down_error: %d\n", accelerate_error, slow_down_error);
                fprintf(stderr, "left_ramp_up: %d\tright_ramp_up: %d\tleft_ramp_down: %d\tright_ramp_down: %d\n", left_ramp_up, right_ramp_up, left_ramp_down, right_ramp_down);
                sleep(1);
            } 
        }
        int ForwardTest(const int speed, const int distance_cm)
        {
            robot.SetForwardHandler<ForwardPIDControl>();
            int gyro_abs_error_sum = 0;
            robot.ForwardCmToAngle(speed, distance_cm, 0, true);
            gyro_abs_error_sum += abs(robot.gyroSensor.get_angle());
            fprintf(stderr, "(Forward)angle: %d\n", robot.gyroSensor.get_angle());
            robot.ForwardCmToAngle(speed, -distance_cm, 0, true);
            gyro_abs_error_sum += abs(robot.gyroSensor.get_angle());
            fprintf(stderr, "(Backward)angle: %d\n", robot.gyroSensor.get_angle());
            return gyro_abs_error_sum;
        }
        void ForwardTests()
        {
            const int SPEED = 1000;
            const int test_amount = 20;
            const double lower_bound = 24.0;
            const double upper_bound = 40.0;

            random_device rd;
            mt19937 gen(rd());

            uniform_real_distribution<> dis(lower_bound, upper_bound);

            int gyro_abs_error_sum = 0;

            robot.ForwardCm(1000, 10);

            for (int i = 0; i < test_amount; i++)
            {
                double distance = dis(gen);
                fprintf(stderr, "distance: %f\n", distance);
                gyro_abs_error_sum += ForwardTest(SPEED, distance);
            }
            fprintf(stderr, "\n\navg gyro abs error: %f\n", static_cast<double>(gyro_abs_error_sum) / test_amount / 2);
            
        }
        void TurnTest()
        {
            const int test_amount = 40;
            fprintf(stderr, "angle: %d\n", robot.gyroSensor.get_angle());
            for (int i = 0; i < test_amount; i++)
            {
                Stopwatch sw;
                sw.start();
                robot.TurnLeft(1000, 90);
                sw.stop();
                fprintf(stderr, "%f seconds\t", sw.elapsedSeconds());
                fprintf(stderr, "angle: %d\t", robot.gyroSensor.get_angle());
                fprintf(stderr, "motor_pos_abs_diff: %d\n", robot.GetPositionDiffAngleAbs());
                robot.PrintMotorPositionInfo();
            }
        }
        void MovementTest()
        {
            for (int i = 0; i < 10; i++)
            {
                robot.ForwardCm(1000, 30);
                robot.TurnRight(1000, 90);
                robot.ForwardCm(1000, 5);
                robot.TurnRight(1000, 90);
                robot.ForwardCm(1000, 10);
                robot.ForwardCm(1000, -10);
                robot.TurnLeft(1000, 90);
                robot.ForwardCm(1000, -5);
                robot.TurnLeft(1000, 90);
                robot.ForwardCm(1000, -30);
            }
            fprintf(stderr, "%f\n", robot.sw.elapsedSeconds());
        }
        void GoUntilColorTest()
        {
            robot.rightColorSensor.set_mode(ColorSensor::MODE_RGB_RAW);
            robot.ForwardCm(1000, 20, false);
            robot.Deceleration(1000, 400, 10, 0, false);
            robot.GoUntilColor(400, robot.rightColorSensor, Color::Black);
        }   
        void CalibrateGyro()
        {
            robot.calibrate_gyro_sign();
        } 
        void CalibrateColors()
        {
            robot.leftColorSensor.calibrate_colors();
            robot.rightColorSensor.calibrate_colors();
        }
        void Calibrate()
        {
            CalibrateGyro();
            CalibrateColors();
        }
        // -21 - 84 grabber

        void GrabberMeres()
        {
            while (true)
            {
                fprintf(stderr, "position: %d\n", robot.grabberMotor.get_position_angle());
            }
        }

        // 406
        // 300 a kocka
        void LifterMeres()
        {
            while (true)
            {
                fprintf(stderr, "position: %d\n", robot.lifterMotor.get_position_angle());
            }
        }
        void ColorMeres()
        {
            while (true)
            {
                fprintf(stderr, "isRed: %d", robot.leftColorSensor.is_color(Color::Red)); 
            }
            
        }
        void ForwardSecTest()
        {
            sleep(1);
            robot.SetForwardHandler<ForwardPIDControl>();
            robot.ForwardSecs(-300, 0.5);
        }
        void GrabberTest()
        {
            robot.grab();
        }
        void TestTest()
        {
            robot.SetTurnOneWheelHandler<TurnOneWheelLinear>();
            TurnOneWheelGyroTest tester(robot);
            tester.Test(10, 1000);
        }
        void Feladat()
        {   
            const int V = 1000;
            robot.lift(20, false);
            robot.ForwardCm(-700, 5, false);
            robot.ForwardSecs(-500, 1, false);
            robot.ForwardCm(V, 1);
            robot.TurnRight(V, 90);
            // robot.GoUntilColor(400, robot.leftColorSensor, Color::Red, false);
            robot.ForwardCm(V, 16);
            Button::ButtonPress();
            robot.grab();
            robot.lift(320);
            robot.ForwardCm(V, 12);
            robot.release(0);
            Button::ButtonPress();
            robot.lift(10);
            robot.grab();
            robot.lift(20);
            robot.ForwardCm(V, -5);
            robot.TurnLeftOneWheel(V, 70);                  
            Button::ButtonPress();
            robot.ForwardCm(V, 40);
            Button::ButtonPress();
            robot.TurnRight(V, 160);
            Button::ButtonPress();
            robot.ForwardCm(-700, 10, false);
            robot.ForwardSecs(-500, 1, false);
            Button::ButtonPress();
            robot.TurnRight(V, 90);
            // robot.GoUntilColor(500, robot.leftColorSensor, Color::Red, false);
            robot.ForwardCm(V, 15);
            robot.grab();
            robot.lift(300);
            Button::ButtonPress();
            robot.ForwardCm(V, 12);
            Button::ButtonPress();
            robot.release(0);
            robot.lift(30);
        }   
        void turn_one_wheel_test()
        {
            for (int i = 0; i < 10; i++)
            {
                robot.TurnRightOneWheel(1000, 90);
            }
            
        }
        void main_test()
        {
            robot.leftMotor.run_forever(500);
            sleep(5);
        }
        void forwardIfNotGood(const int speed, const double cm)
        {
            robot.SetRamp(750,500);
            robot.leftMotor.run_forever(speed);
            robot.rightMotor.run_forever(speed);
            while (robot.GetAbsPositionSumCm() < cm * 2)
            {
            }
            robot.StopBothMotors(MediumMotor::STOP_ACTION_BRAKE);
            robot.waitUntilNotMoving2();
            
        }
        void bemutato1()
        {
            robot.SetForwardHandler<ForwardLinearControl>();
            robot.ForwardCm(1000, 30.0);
            robot.GoUntilColor(1000, robot.leftColorSensor,Color::White);
            robot.lift(300, true, 500);
        }
        void debugColor()
        {
            while (true)
            {
                robot.leftColorSensor.print_rgb();
            }
        }
        void ledShow()
        {
            for (int i = 0; i < 100; i++)
            {
                Led::set_all((i * 10) % 250, 250 - ((i * 10) % 250));
                sleep(0.05);
            }
        }
    private:
        Robot robot;
};

int main()
{
    Test test;
    test.TestTest();

    return 0;
}

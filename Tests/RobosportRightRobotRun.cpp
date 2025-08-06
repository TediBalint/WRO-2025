#include "Robot/RobosportRobot.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Sound.h"
#include <thread>
#include <iostream>
#include <cmath>
#include "Movements/ForwardHandlers/ForwardLinearControl.h"

using namespace std;
using namespace ev3fast;
using namespace robot;

// sima // arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tests/RobosportTests.cpp -I./src -I./Fonts -lpthread
// taktika // arm-linux-gnueabi-g++ -Wno-psabi -o AgaintsBlack $(find src -name "*.cpp") Tests/RobosportTests.cpp -I./src -I./Fonts -lpthread
// arm-linux-gnueabi-g++ -Wno-psabi -o againtsBlitz $(find src -name "*.cpp") Tests/RobosportTests.cpp -I./src -I./Fonts -lpthread

class RobosportTests
{
    public:
        RobosportTests()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D, "", "" , INPUT_4, INPUT_3)
        {
            // robot.leftColorSensor.SetMax(400);
        }
        void calib()
        {
            // robot.CalibrateGyroSign();
            robot.rearColorSensor.calibrate_colors();
        }
        void MovementTest()
        {
            robot.ForwardCm(1000, 80, false);
            // robot.ForwardUntilColorOrCm(400, 5, robot.leftColorSensor, Color::Black);
            robot.utilMotor1.run_forever(1000);
            sleep(2);
            robot.utilMotor1.stop(MediumMotor::STOP_ACTION_COAST);
            robot.ForwardCm(600, -5);
            robot.TurnRightOneWheel(1000, 90);
            robot.TurnLeft(1000, 90);
            robot.ForwardCmRoundAngle(1000, -80, true, 90);
        }
        void moveTest()
        {
            GoForward();
            robot.ButtonPress();
            GoBack();
            
        }
        void AgaintsBlitz()
        {
            Sound::beep();
            robot.touch.TouchStart();
            // robot.ButtonPress();
            robot.StartMotors();
            thread t([&]()
            {
                robot.UtilityControl();
            });
            
            GoForward();
            robot.TurnRightOneWheel(t_s, -20);
            GoBack();
            robot.TurnRightOneWheel(t_s, 50);
            robot.ForwardCm(d_s, 12);
            robot.TurnLeftOneWheel(t_s, 50);
            GoForward(21);

            if(abs(robot.gyroSensor.get_angle()) > 10) robot.TurnRightOneWheel(t_s, abs(robot.gyroSensor.get_angle())-5);
            robot.ForwardCmToAngle(600, -12.0, 0);
            
            GoBack(-25.0);
        
            robot.ForwardCmToAngle(600, 10.0, 0);
            robot.TurnLeftOneWheel(t_s, t_c);
            GoForward();

            GoBack();
            robot.TurnLeftOneWheel(t_s, t_c);
            GoForward();
            sleep(120);
        }
        void startReset()
        {
            robot.RunBothMotorsTimed(-c_s, 300);
            resetGyro();
        }
        void AgaintsBlack()
        {
            Sound::beep();
            robot.touch.TouchStart();
            // robot.ButtonPress();
            thread t([&]()
            {
                robot.UtilityControlAgaintsBlack();
            });

            GoForward();
            robot.TurnRightOneWheel(t_s, -20);
            GoBack();
            robot.TurnRightOneWheel(t_s, 50);
            robot.ForwardCm(d_s, 12);
            robot.TurnLeftOneWheel(t_s, 50);
            robot.ForwardCm(d_s, 30);
            robot.TurnLeftOneWheel(t_s, 75);
            robot.ForwardCm(d_s, 15);
            robot.TurnRightOneWheel(t_s, 30);
            robot.TurnLeftOneWheel(t_s, -45);
            Sound::beep();
            t.join();

        }
        void FullRunTest()
        {
            Sound::beep();
            robot.touch.TouchStart();
            // robot.ButtonPress();
            robot.StartMotors();
            thread t([&]()
            {
                robot.UtilityControl();
            });
            
            GoForward();
            robot.TurnRightOneWheel(t_s, -20);
            GoBack();
            robot.TurnRightOneWheel(t_s, 50);
            robot.ForwardCm(d_s, 12);
            robot.TurnLeftOneWheel(t_s, 50);
            GoForward(21);
            
            
            while(true)
            {
               Loop();
               l_c++;
            }
            t.join();
        }
        void resetGyro()
        {
            if(abs(robot.gyroSensor.get_angle()) < 5) robot.gyroSensor.calibrate_angle_and_rate();
        }
        void Touchtest()
        {
            while(true)
            {
                cerr << robot.touch.isPressed() << "\n";
            }
        }
        void Loop()
        {
            if(abs(robot.gyroSensor.get_angle()) > 10) robot.TurnRightOneWheel(t_s, abs(robot.gyroSensor.get_angle())-5);
            robot.ForwardCmToAngle(600, -12.0, 0);
            if(l_c != 0)
            {
                robot.TurnLeftOneWheel(t_s, t_r);
                robot.TurnRightOneWheel(t_s, t_r);
            }
            
            GoBack(-25.0);
            for(int i = 0; i < 2; i++)
            {
                if(l_c == 1 && i == 1) break;
                robot.ForwardCmToAngle(600, 10.0, 0);
                robot.TurnLeftOneWheel(t_s, t_c);
                GoForward();
                
                if(l_c != 1) robot.TurnLeftOneWheel(t_s, -t_c);
                GoBack();
            }
            robot.ForwardCmToAngle(600, 30.0, 0);
            robot.TurnLeftOneWheel(t_s, t_c);
            robot.ForwardCm(t_s, 30, false);
            // GoForward(10);
            robot.ForwardUntilColorOrCm(c_s, 30, robot.rearColorSensor, Color::Black);
            if(abs(robot.gyroSensor.get_angle()) > 10) robot.TurnLeftOneWheel(t_s, abs(robot.gyroSensor.get_angle())-5);
            
            GoBack();
            robot.TurnRightOneWheel(t_s, t_r);
            robot.TurnLeftOneWheel(t_s, t_r);
            GoForward();
            robot.TurnRightOneWheel(t_s, -t_c);
           
            
            // if(l_c == 1) sleep(12);
            GoBack();
            robot.TurnRightOneWheel(t_s, t_r_c);
            GoForward();
            robot.TurnRightOneWheel(t_s, -t_r_c);
            if(l_c < 2) sleep(10);
            else if(l_c == 1)
            {
                GoBack();
                robot.TurnRightOneWheel(t_s, t_r_c);
                GoForward();
                robot.TurnRightOneWheel(t_s, -t_r_c);
            }
           

            GoBack();
            robot.TurnRightOneWheel(t_s, t_r_c);
            robot.TurnLeftOneWheel(t_s, t_r_c);
            GoForward();
            
            // for(int i = 0; i < 2; i++)
            // {
            //     GoBack();
            //     robot.TurnRightOneWheel(t_s, t_r_c);
            //     GoForward();
            //     if(i != 1) robot.TurnRightOneWheel(t_s, -t_r_c);
            // }
        }
        void StallTest()
        {
            robot.StartMotors();
            while(true)
            {
                cerr << robot.utilMotor1.get_state() << "\n";
            }
        }
        void GoBack(const double dist = -30.0)
        {
            robot.ForwardCmToAngle(d_s, dist, 0, false);
            robot.Deceleration(d_s, c_s, -16.0, 0, false);
            robot.RunBothMotorsTimed(-c_s, 800);
        }
        void GoForward(const double dist = 35.0)
        {
            robot.ForwardCmToAngle(d_s, dist, 0, false);
            robot.Deceleration(d_s, c_s, 16.0, 0, false);
            robot.ForwardUntilColorOrCm(c_s, 15, robot.rearColorSensor, Color::Black);
        }
        void ColorMeres()
        {
            while(true)
            {
                cerr << robot.rearColorSensor.is_color(Color::Black) << "  ";
                robot.rearColorSensor.print_rgb();
                sleep(1);
            }
        }
        void UntilColorTest()
        {
            robot.ForwardUntilColorOrCm(300, 50, robot.rearColorSensor, Color::Black);
        }

    private:
        RobosportRobot robot;
        const int d_s = 1000;
        const int t_s = 600;
        const int c_s = 300;

        const int t_c = 20;
        const int t_r_c = 25;
        const int t_r = 30;
        const int gyro_tol = 5;

        int l_c = 0;
};

int main()
{
    sleep(5);
    RobosportTests test;
    test.AgaintsBlack();
    // test.AgaintsBlitz();
    return 0; 
}
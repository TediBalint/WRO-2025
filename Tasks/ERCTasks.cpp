#include "Robot/Robot.h"

using namespace std;
using namespace ev3fast;
using namespace robot;

// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tasks/ERCTasks.cpp -I./src -I./Fonts -lpthread

class ERCTasks
{
    public:
        ERCTasks()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D, INPUT_2, INPUT_1, INPUT_4)
        {
        }
        void FullRun()
        {
            task1();
            task2();
        }
    private:
        void task1()
        {
            robot.ForwardCm(1000, 50);
        }
        void task2()
        {

        }
        Robot robot;

};

int main()
{
    ERCTasks tasks;    
    return 0;
}
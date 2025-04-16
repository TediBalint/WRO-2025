#include "Robot/Robot.h"

using namespace std;
using namespace ev3fast;
using namespace robot;

// arm-linux-gnueabi-g++ -Wno-psabi -o ColorCalib $(find src -name "*.cpp") Tests/Calibration.cpp -I./src -I./Fonts -lpthread


int main()
{
    Robot robot(OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D, INPUT_2, INPUT_1, INPUT_4);
    robot.CalibrateColorSensors();
    return 0;
}
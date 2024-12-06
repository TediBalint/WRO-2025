#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2Camera.h"
#include "EV3Fast/Stopwatch.h"
#include "EV3Fast/Button.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2Structs.h"
#include <vector>
#include <string>
#include <iostream>

using namespace std;
using namespace ev3fast;

// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tests/CameraTest.cpp -I./src -I./Fonts -lpthread

int main()
{
    Pixy2Camera pixy2(1);
    Stopwatch sw;
    GetVersionResponse res;
    cerr << pixy2.GetFirmwareVersion() << endl;
    cerr << to_string(pixy2.GetFPS()) << endl;
    while (true)
    {
        pixy2.GetBlockResponse(1, 0);
        sleep(0.5);
    }
    

    return 0;
}
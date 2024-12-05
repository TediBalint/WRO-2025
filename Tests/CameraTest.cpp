#include "EV3Fast/Devices/I2CSensors/Pixy2Camera.h"
#include "EV3Fast/Button.h"
#include <vector>
#include <iostream>

using namespace std;
using namespace ev3fast;

// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tests/CameraTest.cpp -I./src -I./Fonts -lpthread

int main()
{
    Pixy2Camera pixy2(1);
    // cerr << pixy2.GetFirmwareVersion() << endl;
    while (!Button::enter.pressed())
    {
        pixy2.PrintColor(50, 50);
    }
    
    
    return 0;
}
#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2Camera.h"
#include "EV3Fast/Stopwatch.h"
#include "EV3Fast/Button.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2Structs.h"
#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2CameraObject.h"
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
    cerr << pixy2.GetFirmwareVersion() << endl;
    cerr << to_string(pixy2.GetFPS()) << endl;
    vector<Pixy2CameraObject> objects;
    int i;
    const double sample_time =  10.0;
    sw.reset();
    sw.start();
    const uint8_t sigmap = Pixy2Camera::GetSigmapFromVector({1,2});
    while (sw.elapsedSeconds() <= sample_time)
    {
        i++;
        pixy2.ReadCameraObjects(3, 200, objects);
        for(int i = 0; i < objects.size(); i++)
        {
            cerr << objects[i].ToString() << endl;
        }
        cerr << endl;
        sleep(0.5);
    }
    cerr << "loop ran: " << i / sample_time << " times per second" << endl;
    

    return 0;
}
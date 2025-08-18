#include "Robot/RobosportRightRobot.h"
#include "EV3Fast/Funcs.h"
#include "EV3Fast/Button.h"
#include "EV3Fast/Color/Color.h"

using namespace std;
using namespace ev3fast;
using namespace robot;

// arm-linux-gnueabi-g++ -Wno-psabi -o main $(find src -name "*.cpp") Tests/ColorTest.cpp -I./src -I./Fonts -lpthread

class ColorTest
{
    public:
        ColorTest()
        : robot(OUTPUT_B, OUTPUT_C, OUTPUT_A, OUTPUT_D, INPUT_2, INPUT_1, INPUT_4, INPUT_3)
        {
            testColor();     
        }
        
    private:
        void testColor()
        {
            robot.leftColorSensor.SetMax(400);
            robot.rightColorSensor.SetMax(400);
            while (!Button::enter.pressed())
            {
                if(robot.rightColorSensor.get_rgb()[0] > 80) robot.rightColorSensor.print_rgb();
            }
            // R: 63 G: 87 B: 156 - Kék
            // R: 251 G: 248 B: 250 - Fehér
            // R: 40 G: 36 B: 38 - Fekete
            // R: 166 G: 44 B: 54 - Piros
            // R: 116 G: 174 B: 167 - Hegyi cyan
            // R: 230 G: 168 B: 93 - Sárga közép
            
        }
        void testRearColor()
        {
            while (true)
            {
                sleep(0.5);
                robot.rearColorSensor.print_rgb();
            }
        }
        void testColorAlignment()
        {
            robot.AlignOnColor(200, Color::Black);
        }
        RobosportRightRobot robot;
};

int main()
{
    ColorTest tasks;  
    return 0;
}
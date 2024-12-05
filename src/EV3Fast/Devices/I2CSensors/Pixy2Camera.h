#ifndef PIXY2CAMERA_H
#define PIXY2CAMERA_H

#include "EV3Fast/Devices/I2CSensor.h"
#include "EV3Fast/Color/Color.h"
#include <vector>
#include <string>

namespace ev3fast
{
    class Pixy2Camera : public I2CSensor
    {
        public:
            Pixy2Camera(const int input_port);
            std::vector<int> GetScaledPositionOfSig(const uint8_t sig);
            std::string GetFirmwareVersion();
            void PrintColor(const uint8_t x, const uint8_t y);
        private:
            uint8_t* get_data_of_sig(const uint8_t sig); 
            void scale_vector(std::vector<int>& inputVec);
            constexpr static double scalar = 0.6;    
    };
}

#endif // !PIXY2CAMERA_H
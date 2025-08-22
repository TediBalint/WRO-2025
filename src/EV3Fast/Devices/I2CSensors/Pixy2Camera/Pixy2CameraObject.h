#ifndef PIXY2CAMERAOBJECT_H
#define PIXY2CAMERAOBJECT_H

#include "Pixy2Structs.h"
#include <utility>
#include <string>
#include <cstdint>

namespace ev3fast
{
    class Pixy2CameraObject
    {
        public:
            Pixy2CameraObject(GetBlocksResponse response);
            Pixy2CameraObject(const uint8_t* buffer);
            std::string ToString() const;
            const bool IsValid() const;

            const int GetLeft() const;
            const int GetRight() const;
            const int GetBot() const;
            const int GetTop() const;

            std::pair<int, int> position;
            std::pair<int, int> rect_size;
            int angle;
            int age;
            int tracking_index;
            int signiture;
    };
}

#endif // PIXY2CAMERAOBJECT_H
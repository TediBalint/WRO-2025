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
        private:
            std::pair<int, int> _position;
            std::pair<int, int> _rect_size;
            int _angle;
            int _age;
            int _tracking_index;
            int _signiture;
    };
}

#endif // PIXY2CAMERAOBJECT_H
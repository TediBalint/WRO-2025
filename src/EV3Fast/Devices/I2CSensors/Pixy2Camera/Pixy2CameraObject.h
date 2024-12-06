#ifndef PIXY2CAMERAOBJECT_H
#define PIXY2CAMERAOBJECT_H

#include "Pixy2Structs.h"
#include <utility>


namespace ev3fast
{
    class Pixy2CameraObject
    {
        public:
            Pixy2CameraObject(GetBlocksResponse response);
        private:
            std::pair<int, int> pos;
            std::pair<int, int> width_height;
            
    }
}


#endif // PIXY2CAMERAOBJECT_H
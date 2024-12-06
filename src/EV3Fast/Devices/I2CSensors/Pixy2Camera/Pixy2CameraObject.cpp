#include "Pixy2CameraObject.h"
namespace ev3fast
{
    Pixy2CameraObject::Pixy2CameraObject(GetBlocksResponse response)
    : x(response.xCenter), y(response.yCenter), width(response.width), height(response.height)
    {
    }
}

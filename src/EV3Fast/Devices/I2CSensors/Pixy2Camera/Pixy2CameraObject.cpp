#include "Pixy2CameraObject.h"
#include <sstream>

#define MAX_SIGNITURE 255
#define MAX_WIDTH 316
#define MAX_HEIGHT 208
#define ANGLE_LIMIT 180
#define MAX_TRACKING_INDEX 255
#define MAX_AGE 255

namespace ev3fast
{
    Pixy2CameraObject::Pixy2CameraObject(GetBlocksResponse response)
    : _position(std::pair<int,int>(static_cast<int>(response.xCenter), static_cast<int>(response.yCenter))), _rect_size(std::pair<int,int>(static_cast<int>(response.width),  static_cast<int>(response.height))),
    _angle(static_cast<int>(response.angle)), _age(static_cast<int>(response.age)), _tracking_index(static_cast<int>(response.trackingIndex)), _signiture(static_cast<int>( response.signature))
    {
    }
    Pixy2CameraObject::Pixy2CameraObject(const uint8_t *buffer)
    {
        _signiture = *reinterpret_cast<const uint16_t*>(buffer);
        _position.first = *reinterpret_cast<const uint16_t*>(buffer + 2);  
        _position.second = *reinterpret_cast<const uint16_t*>(buffer + 4); 
        _rect_size.first = *reinterpret_cast<const uint16_t*>(buffer + 6); 
        _rect_size.second = *reinterpret_cast<const uint16_t*>(buffer + 8);
        _angle = *reinterpret_cast<const uint16_t*>(buffer + 10); 
        _age = *reinterpret_cast<const uint8_t*>(buffer + 12);   
        _tracking_index = *reinterpret_cast<const uint8_t*>(buffer + 13);  
    }
    std::string Pixy2CameraObject::ToString() const
    {
        std::stringstream ss;
        ss << "x: " << _position.first << " y: " << _position.second << " width: " << _rect_size.first << " height: " << _rect_size.second << " angle: " << _angle << " age: " << _age << " tracking_index: " << _tracking_index << " signiature: " << _signiture;
        return ss.str();
    }
    const bool Pixy2CameraObject::IsValid() const
    {
        return  _signiture <= MAX_SIGNITURE && _signiture >= 0 &&
        _position.first <= MAX_WIDTH - 1 && _position.first >= 0 &&
        _position.second <= MAX_HEIGHT - 1 && _position.second >= 0 &&
        _rect_size.first <= MAX_WIDTH && _rect_size.first >= 0 &&
        _rect_size.second <= MAX_HEIGHT && _rect_size.second >= 0 &&
        _angle <= ANGLE_LIMIT && _angle >= -ANGLE_LIMIT &&
        _tracking_index <= MAX_TRACKING_INDEX && _tracking_index >= 0 &&
        _age <= MAX_AGE && _age >= 0;
    }
}

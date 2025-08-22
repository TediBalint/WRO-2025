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
    : position(std::pair<int,int>(static_cast<int>(response.xCenter), static_cast<int>(response.yCenter))), rect_size(std::pair<int,int>(static_cast<int>(response.width),  static_cast<int>(response.height))),
    angle(static_cast<int>(response.angle)), age(static_cast<int>(response.age)), tracking_index(static_cast<int>(response.trackingIndex)), signiture(static_cast<int>( response.signature))
    {
    }
    Pixy2CameraObject::Pixy2CameraObject(const uint8_t *buffer)
    {
        signiture = *reinterpret_cast<const uint16_t*>(buffer);
        position.first = *reinterpret_cast<const uint16_t*>(buffer + 2);  
        position.second = *reinterpret_cast<const uint16_t*>(buffer + 4); 
        rect_size.first = *reinterpret_cast<const uint16_t*>(buffer + 6); 
        rect_size.second = *reinterpret_cast<const uint16_t*>(buffer + 8);
        angle = *reinterpret_cast<const uint16_t*>(buffer + 10); 
        age = *reinterpret_cast<const uint8_t*>(buffer + 12);   
        tracking_index = *reinterpret_cast<const uint8_t*>(buffer + 13);  
    }
    const int Pixy2CameraObject::GetLeft() const 
    {
        return position.first - rect_size.first / 2;
    }

    const int Pixy2CameraObject::GetRight() const
    {
        return position.first + rect_size.first / 2;
    }
    const int Pixy2CameraObject::GetBot() const 
    {
        return position.second + rect_size.second / 2;
    }

    const int Pixy2CameraObject::GetTop() const 
    {
        return position.second - rect_size.second / 2;
    }

    std::string Pixy2CameraObject::ToString() const
    {
        std::stringstream ss;
        ss << "x: " << position.first << " y: " << position.second << " width: " << rect_size.first << " height: " << rect_size.second << " angle: " << angle << " age: " << age << " tracking_index: " << tracking_index << " signiature: " << signiture;
        return ss.str();
    }
    const bool Pixy2CameraObject::IsValid() const
    {
        return  signiture <= MAX_SIGNITURE && signiture >= 0 &&
        position.first <= MAX_WIDTH - 1 && position.first >= 0 &&
        position.second <= MAX_HEIGHT - 1 && position.second >= 0 &&
        rect_size.first <= MAX_WIDTH && rect_size.first >= 0 &&
        rect_size.second <= MAX_HEIGHT && rect_size.second >= 0 &&
        angle <= ANGLE_LIMIT && angle >= -ANGLE_LIMIT &&
        tracking_index <= MAX_TRACKING_INDEX && tracking_index >= 0 &&
        age <= MAX_AGE && age >= 0;
    }
}

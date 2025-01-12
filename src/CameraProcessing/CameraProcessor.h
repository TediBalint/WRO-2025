#ifndef CAMERAPROCESSOR_H
#define CAMERAPROCESSOR_H

#include "BallObject.h"
#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2CameraObject.h"
#include <vector>

namespace CameraProcessing
{

    class CameraProcessor
    {
        public:
            void ProcessCameraInfo(std::vector<ev3fast::Pixy2CameraObject> pixy2_camera_objects);
            inline const std::vector<BallObject>& GetObjects() const
            {
                return _ball_objects;
            }
        private:
            std::vector<BallObject> _ball_objects;

    };
}

#endif // !CAMERAPROCESSOR_H
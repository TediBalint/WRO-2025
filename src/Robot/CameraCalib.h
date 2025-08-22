#ifndef CAMERACALIB_H
#define CAMERACALIB_H

#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2CameraObject.h"
#include <vector>
#include <utility>
#include <string>

namespace robot
{
    class CameraCalib
    {
        public:
            void SaveCalib(ev3fast::Pixy2CameraObject obj);
            bool IsInside(ev3fast::Pixy2CameraObject obj, double RatioToRect = RatioToRect) const;
        private:
            void load_calib();
            inline bool is_valid_calib() const {return left_calib >= 0 && right_calib >= 0 && top_calib >= 0 && bot_calib >= 0;}

            int left_calib = 1;
            int right_calib = -1;
            int top_calib = -1;
            int bot_calib = -1;

            static const std::string CAMERA_CALIB_FILE_NAME;
            // ratio to the actual rect of the object (smaller means smaller rectangle)
            constexpr static double RatioToRect = 0.5;


    };
}

#endif // !CAMERACALIB_H

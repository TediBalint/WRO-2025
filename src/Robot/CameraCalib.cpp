#include "CameraCalib.h"
#include "EV3Fast/Cache.h"
#include <fstream>
#include <iostream>

namespace robot
{
    const std::string CameraCalib::CAMERA_CALIB_FILE_NAME = "gyro_sign";

    void CameraCalib::SaveCalib(ev3fast::Pixy2CameraObject obj)
    {
        std::string filename = ev3fast::Cache::CACHE_DIR_BASE + "/" + CAMERA_CALIB_FILE_NAME + ".txt";
        std::ofstream stream(filename, std::ios::trunc);
        if (!stream.is_open()) 
        {
            fprintf(stderr, "ERROR: could not open file %s for saving CAMERA CALIB\n", filename.c_str());
            return;
        }
        stream << left_calib  << " "
            << right_calib << " "
            << top_calib   << " "
            << bot_calib   << "\n";

        stream.close();    
    }

    bool CameraCalib::IsInside(ev3fast::Pixy2CameraObject obj, double RatioToRect) const
    {
        int x_offset = static_cast<int>((RatioToRect-1.0)/2 * obj.rect_size.first);
        int y_offset = static_cast<int>((RatioToRect-1.0)/2 * obj.rect_size.second);

        bool horizontal_overlap = (obj.GetRight() + x_offset  >= left_calib) && (obj.GetLeft() - x_offset <= right_calib);
        bool vertical_overlap   = (obj.GetBot() + y_offset  >= top_calib)  && (obj.GetTop() - y_offset <= bot_calib);

        return horizontal_overlap && vertical_overlap && is_valid_calib();
    }
    void CameraCalib::load_calib()
    {
        std::string filename = ev3fast::Cache::CACHE_DIR_BASE + "/" + CAMERA_CALIB_FILE_NAME + ".txt";
        std::ifstream stream(filename);

        if (!stream.is_open()) 
        {
            fprintf(stderr, "WARNING: could not find CAMERA CALIB in: %s -> DEFAULTING TO 0\n", filename.c_str());
            return;
        }

        int l, r, t, b;
        stream >> l >> r >> t >> b;

        if (stream.fail()) 
        {
            fprintf(stderr, "WARNING: file %s does not contain valid numeric CAMERA CALIB -> DEFAULTING TO 0\n", filename.c_str());
        } 
        else 
        {
            left_calib  = l;
            right_calib = r;
            top_calib   = t;
            bot_calib   = b;
        }

        stream.close();
    }
}
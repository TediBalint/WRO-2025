#ifndef COLORSENSOR_H
#define COLORSENSOR_H

#include <string>
#include <array>
#include <fstream>
#include "EV3Fast/Devices/Sensor.h"
#include "EV3Fast/Color/Color.h"


namespace ev3fast
{
    class ColorSensor : public Sensor
    {
        private:
            static const std::string REFL_CALIB_FILE_NAME_BASE;
            static const std::string COL_CALIB_FILE_NAME_BASE;
            static const std::string _DIRVER_NAME;

            int _white_value;
            int _black_value;

            int _red_max;
            int _green_max;
            int _blue_max;
            
        public:
            static constexpr char MODE_COL_REFLECT[] = "COL-REFLECT";
            static constexpr char MODE_COL_AMBIENT[] = "COL-AMBIENT";
            static constexpr char MODE_COL_COLOR[] = "COL-COLOR";
            static constexpr char MODE_REF_RAW[] = "REF-RAW";
            static constexpr char MODE_RGB_RAW[] = "RGB-RAW";

            static constexpr int COLOR_NOCOLOR = 0;
            static constexpr int COLOR_BLACK = 1;
            static constexpr int COLOR_BLUE = 2;
            static constexpr int COLOR_GREEN = 3;
            static constexpr int COLOR_YELLOW = 4;
            static constexpr int COLOR_RED = 5;
            static constexpr int COLOR_WHITE = 6;
            static constexpr int COLOR_BROWN = 7;

            static const std::array<std::string, 8> COLORS;        

            ColorSensor(const std::string& port);

            int8_t get_color_value() const;
            
            int8_t get_reflected_light_intensity();
            int8_t get_ambient_light_intensity();
            int8_t get_color();
            std::string get_color_name();

            int16_t* get_raw_data() const;
            int16_t* get_rgb() const;

            int16_t get_red() const;
            int16_t get_green() const;
            int16_t get_blue() const;

            int16_t get_calibration_reflection_data();
            void calibrate_colors();
            void calibrate_reflection();

            void load_refl_calib_data();
            void load_col_calib_data();

            int get_reflection();
            
            bool is_color(const Color color) const;
            void print_rgb() const; 
            void SetMax(const int value);

            const int GetRGBSum() const;
            const bool is_purple() const;
              
        };
}

#endif // COLORSENSOR_H
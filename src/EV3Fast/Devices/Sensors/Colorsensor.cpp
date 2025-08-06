#include "ColorSensor.h"
#include "EV3Fast/Sound.h"
#include "EV3Fast/Button.h"
#include "EV3Fast/Cache.h"


namespace ev3fast
{
    const std::string ColorSensor::REFL_CALIB_FILE_NAME_BASE = "reflection_values";
    const std::string ColorSensor::COL_CALIB_FILE_NAME_BASE = "color_values";

    constexpr char ColorSensor::MODE_COL_REFLECT[];
    constexpr char ColorSensor::MODE_COL_AMBIENT[];
    constexpr char ColorSensor::MODE_COL_COLOR[];
    constexpr char ColorSensor::MODE_REF_RAW[];
    constexpr char ColorSensor::MODE_RGB_RAW[];

    constexpr int ColorSensor::COLOR_NOCOLOR;
    constexpr int ColorSensor::COLOR_BLACK;
    constexpr int ColorSensor::COLOR_BLUE;
    constexpr int ColorSensor::COLOR_GREEN;
    constexpr int ColorSensor::COLOR_YELLOW;
    constexpr int ColorSensor::COLOR_RED;
    constexpr int ColorSensor::COLOR_WHITE;
    constexpr int ColorSensor::COLOR_BROWN;

    const std::array<std::string, 8> ColorSensor::COLORS = 
    {
        "NoColor",
        "Black",
        "Blue",
        "Green",
        "Yellow",
        "Red",
        "White",
        "Brown"
    };

    ColorSensor::ColorSensor(const std::string &port) : Sensor(port, "lego-ev3-color")
    {
        _red_max = 300;
        _green_max = 300;
        _blue_max = 300;
        load_col_calib_data();
        load_refl_calib_data();
        set_mode(MODE_RGB_RAW);
    }
    // ENSURE SENSOR IS IN CORRECT MODE BEFORE CALLING
    //
    // this method can replace reflected_light_intensity, ambient_light_intensity and color properties of ev3fast.py 
    // however before calling you have to make sure you set the _mode attribute of the colorsensor to the correct value
    // advantage is that this is lower level, you dont have to call ensure_mode before every call of get_color_value(), just once
    //
    // reflected_light_intensity -> MODE_COL_REFLECT
    // ambient_light_intensity -> MODE_COL_AMBIENT
    // color -> MODE_COL_COLOR
    int8_t ColorSensor::get_color_value() const
    {
        int8_t data;
        pread(_fd_bin_data, &data, sizeof(data), 0);
        return data;
    }
    int8_t ColorSensor::get_reflected_light_intensity()
    {
        ensure_mode(MODE_COL_REFLECT);
        return get_color_value();
    }
    int8_t ColorSensor::get_ambient_light_intensity()
    {
        ensure_mode(MODE_COL_AMBIENT);
        return get_color_value();
    }
    int8_t ColorSensor::get_color()
    {
        ensure_mode(MODE_COL_COLOR);
        return get_color_value();
    }
    std::string ColorSensor::get_color_name()
    {
        return COLORS[int(get_color())];
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t *ColorSensor::get_raw_data() const
    {
        int16_t* outPut = new int16_t[3];
        uint8_t buffer[6];
        pread(_fd_bin_data, &buffer, sizeof(buffer), 0);
        for (int i = 0; i < 3; i++)
        {
            std::memcpy(&outPut[i], buffer + sizeof(outPut[0]) * i, sizeof(outPut[i]));
        }
        return outPut;
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t *ColorSensor::get_rgb() const
    {
        int16_t* outPut = get_raw_data();
        outPut[0] = (outPut[0] * 255) / _red_max;
        outPut[1] = (outPut[1] * 255) / _green_max;
        outPut[2] = (outPut[2] * 255) / _blue_max;
        return outPut;
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t ColorSensor::get_red() const
    {
        int16_t red;
        pread(_fd_bin_data, &red, sizeof(red), 0);
        return red;
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t ColorSensor::get_green() const
    {
        int16_t green;
        pread(_fd_bin_data, &green, sizeof(green), 2);
        return green;
    }
    // ensure sensor is in MODE_RGB_RAW before calling
    int16_t ColorSensor::get_blue() const
    {
        int16_t blue;
        pread(_fd_bin_data, &blue, sizeof(blue), 4);
        return blue;
    }
    int16_t ColorSensor::get_calibration_reflection_data()
    {
        ensure_mode(MODE_REF_RAW);
        int16_t val;
        pread(_fd_bin_data, &val, 2, 0);
        return val;
    }
    void ColorSensor::calibrate_colors()
    {
        set_mode(MODE_RGB_RAW);
        Sound::speak("White", true);
        Button::ButtonPress();
        int16_t* raw = get_raw_data();
        _red_max = raw[0];
        _green_max = raw[1];
        _blue_max = raw[2];

        std::ofstream stream(Cache::CACHE_DIR_BASE + "/" +COL_CALIB_FILE_NAME_BASE + ":" + _port + ".txt");

        stream << _red_max << "\n" << _green_max << "\n" << _blue_max;
        stream.close();

        fprintf(stderr, "red: %d\ngreen: %d\nblue: %d\n", _red_max, _green_max, _blue_max);
    }
    void ColorSensor::calibrate_reflection()
    {
        Sound::speak("White", true);
        Button::ButtonPress();
        _white_value = get_calibration_reflection_data();
        Sound::speak("Black");
        Button::ButtonPress();
        _black_value = get_calibration_reflection_data();
        
        std::ofstream stream(Cache::CACHE_DIR_BASE + "/" + REFL_CALIB_FILE_NAME_BASE + ":" + _port + ".txt");

        stream << _white_value << "\n" << _black_value;
        stream.close();

        fprintf(stderr, "White: %d\nBlack: %d\n", _white_value, _black_value);
    }
    void ColorSensor::load_refl_calib_data()
    {
        std::ifstream stream(Cache::CACHE_DIR_BASE + "/" + REFL_CALIB_FILE_NAME_BASE + ":" + _port + ".txt");
        if(!stream.is_open())
        {
            fprintf(stderr, "WARNING: could not find refl_calib_data in: %s\n", (Cache::CACHE_DIR_BASE + "/" + REFL_CALIB_FILE_NAME_BASE + _port + ".txt").c_str());
            return;
        }
        std::string text;
        getline(stream, text);
        _white_value = std::stoi(text);
        getline(stream, text);
        _black_value = std::stoi(text);
        stream.close();
    }
    void ColorSensor::load_col_calib_data()
    {
        std::ifstream stream(Cache::CACHE_DIR_BASE + "/" + COL_CALIB_FILE_NAME_BASE + ":" + _port + ".txt");
        if(!stream.is_open())
        {
            fprintf(stderr, "WARNING: could not find col_calib_data in: %s\n", (Cache::CACHE_DIR_BASE + "/" + COL_CALIB_FILE_NAME_BASE + _port + ".txt").c_str());
            return;
        }
        std::string text;
        getline(stream, text);
        _red_max = std::stoi(text);
        getline(stream, text);
        _green_max = std::stoi(text);
        getline(stream, text);
        _blue_max = std::stoi(text);
        stream.close();
    }

    int ColorSensor::get_reflection()
    {
        int diff = _black_value - _white_value;
        return (_black_value - get_reflected_light_intensity()) * 100 / diff;
    }

    bool ColorSensor::is_color(const Color color) const
    {
        return color.is_color(get_rgb());
    }

    void ColorSensor::print_rgb() const
    {
        int16_t* rgb = get_rgb();
        fprintf(stderr, "R: %d G: %d B: %d\n", rgb[0], rgb[1], rgb[2]);
    }
    void ColorSensor::SetMax(const int value)
    {
        _red_max = value;
        _green_max = value;
        _blue_max = value;
    }
    const int ColorSensor::GetRGBSum() const
    {
        int16_t* outPut = get_rgb();
        return outPut[0] + outPut[1] + outPut[2];
    }
    const bool ColorSensor::is_purple() const
    {
        int16_t* rgbVals = get_rgb();
        const int sum = rgbVals[0] + rgbVals[1] + rgbVals[2];
        if(sum > 30)
        {
            return (rgbVals[0] > rgbVals[1] && rgbVals[2] > rgbVals[1] && rgbVals[2] > 4 && rgbVals[0] + rgbVals[1] > 5);
        }
        else if(sum > 5)
        {
            return (rgbVals[2] - rgbVals[1] > 4 && rgbVals[0] > rgbVals[1] && rgbVals[2] > rgbVals[1] && rgbVals[2] > 2);
        }
        else
        {
            return (rgbVals[2] >= rgbVals[1] + 3 && rgbVals[0] >= rgbVals[1] + 3);
        }
        
        
    }
}
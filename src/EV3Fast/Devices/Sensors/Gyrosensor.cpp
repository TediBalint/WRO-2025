#include "GyroSensor.h"
#include <unistd.h>  
#include <cstdio>    
#include <cstdlib> 
#include "EV3Fast/Cache.h"
#include "EV3Fast/Sound.h"
#include "EV3Fast/Button.h"
#include "EV3Fast/Funcs.h"


namespace ev3fast
{
    const std::string GyroSensor::GYRO_SIGN_FILE_NAME = "gyro_sign";

    constexpr char GyroSensor::MODE_GYRO_ANG[];
    constexpr char GyroSensor::MODE_GYRO_CAL[];
    constexpr char GyroSensor::MODE_GYRO_FAS[];
    constexpr char GyroSensor::MODE_GYRO_G_A[];
    constexpr char GyroSensor::MODE_GYRO_RATE[];
    constexpr char GyroSensor::MODE_TILT_ANG[];
    constexpr char GyroSensor::MODE_TILT_RATE[];

    void GyroSensor::load_sign()
    {
        std::ifstream stream(Cache::CACHE_DIR_BASE + "/" + GYRO_SIGN_FILE_NAME + ".txt");
        if(!stream.is_open())
        {
            fprintf(stderr, "WARNING: could not find GYRO SIGN in: %s -> DEFAULTING TO 1\n", (Cache::CACHE_DIR_BASE + "/" + GYRO_SIGN_FILE_NAME + ".txt").c_str());
            _sign = 1;
            return;
        }
        std::string text;
        getline(stream, text);
        if(!is_numeric(text))
        {
            _sign = 1;
           fprintf(stderr, "WARNING: file %s does not contain numeric GYRO SIGN -> DEFAULTING TO 1\n", (Cache::CACHE_DIR_BASE + "/" + GYRO_SIGN_FILE_NAME + ".txt").c_str());
        }
        else
        {
            _sign = std::stoi(text);
        }
        stream.close();       
        return;
    }

    GyroSensor::GyroSensor(const std::string &port) : Sensor(port, "lego-ev3-gyro")
    {
        load_sign();
        calibrate_angle_and_rate();
        // calibrate_angle();
    }

    // IMPORTANT to ensure before that mode is MODE_GYRO_ANG or MODE_GYRO_G_A
    int16_t GyroSensor::get_angle_raw() const 
    {
        int16_t value;
        pread(_fd_bin_data, &value, sizeof(value), 0);
        return value;
    }

    // IMPORTANT to ensure before that mode is MODE_GYRO_G_A
    // erre visszatérek bazdmeg
    int16_t GyroSensor::get_rate() const 
    {
        // valamiért igy nem volt jo nemtom miért geci
        // int16_t value;
        // pread(_fd_bin_data, &value, sizeof(value), 2);
        // return value;
        
        return get_angle_and_rate().second;
    }

    // IMPORTANT to ensure before that mode is MODE_GYRO_G_A
    std::pair<int16_t, int16_t> GyroSensor::get_angle_and_rate() const 
    {
        std::pair<int16_t, int16_t> outPut;
        pread(_fd_bin_data, &outPut, sizeof(outPut), 0);
        outPut.first = (outPut.first - _offset) * _sign;
        outPut.second *= _sign;
        return outPut;
    }
    
    int16_t GyroSensor::get_fast_rate() const
    {
        int16_t value;
        pread(_fd_bin_data, &value, sizeof(value), 0);
        return value;
    }
    // Calibrates for angle mode
    void GyroSensor::calibrate_angle()
    {
        ensure_mode(MODE_GYRO_CAL);
        sleep(0.5);
        ensure_mode(MODE_GYRO_RATE);
        ensure_mode(MODE_GYRO_ANG);
        sleep(0.5);
    }
    void GyroSensor::calibrate_angle_and_rate()
    {
        ensure_mode(MODE_GYRO_CAL);
        // sleep(0.5);
        sleep(0.5);
        ensure_mode(MODE_GYRO_ANG);
        ensure_mode(MODE_GYRO_G_A);
        sleep(0.5);
        // sleep(0.5);
    }
}
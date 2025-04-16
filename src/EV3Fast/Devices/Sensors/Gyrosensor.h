#ifndef GYROSENSOR_H
#define GYROSENSOR_H

#include <string>
#include <utility>
#include <fstream>
#include <cmath>
#include "EV3Fast/Devices/Sensor.h"



namespace ev3fast
{
    class GyroSensor : public Sensor 
    {
        private:
            static const std::string _DIRVER_NAME;

            void load_sign();

            int _offset = 0;
            int _sign;

            // not tested
            
            // not tested
            inline int get_rounded_raw_angle(const int round_to_next_angle) {return std::round(static_cast<double>(get_angle_raw()) / round_to_next_angle) * round_to_next_angle;}


        public:
            static const std::string GYRO_SIGN_FILE_NAME;

            static constexpr char MODE_GYRO_ANG[] = "GYRO-ANG";
            static constexpr char MODE_GYRO_CAL[] = "GYRO-CAL";
            static constexpr char MODE_GYRO_FAS[] = "GYRO-FAS";
            static constexpr char MODE_GYRO_G_A[] = "GYRO-G&A";
            static constexpr char MODE_GYRO_RATE[] = "GYRO-RATE";
            static constexpr char MODE_TILT_ANG[] = "TILT-ANGLE";
            static constexpr char MODE_TILT_RATE[] = "TILT-RATE";

            GyroSensor(const std::string& port);
            int16_t get_angle_raw() const;
            int16_t get_rate() const;

            std::pair<int16_t, int16_t> get_angle_and_rate() const;
            
            int16_t get_fast_rate() const;

            void calibrate_angle();
            void calibrate_angle_and_rate();

            // positive is right negative is left
            inline int get_angle() const
            {
                return _sign * (get_angle_raw() - _offset);
            }
            inline void calibrate_on_wall(){_offset = _sign * (get_rounded_raw_angle(90) - get_angle_raw());}
            inline int get_rounded_angle(const int round_to_next_angle) {return std::round(static_cast<double>(get_angle()) / round_to_next_angle) * round_to_next_angle;} const
            inline int get_next_angle(const int round_angle){return static_cast<int>(std::round(static_cast<double>(get_angle() + round_angle) / round_angle) * round_angle);} const
            inline int get_sign(){return _sign;}
            inline void set_offset(const int offset) {_offset = offset;}
    };  

}

#endif // GYROSENSOR_H

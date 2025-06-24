#ifndef ROBOSPORTROBOT2_H
#define ROBOSPORTROBOT2_H 

#include "Robot.h"
#include "EV3Fast/Devices/Motors/Largemotor.h"
#include "EV3Fast/Funcs.h"

namespace robot
{
    class RobosportRobot2 : public Robot
    {
        public:
            RobosportRobot2
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& large_motor_port,
                const std::string& left_color_sensor_port, const std::string& right_color_sensor_port,
                const std::string& gyro_sensor_port, const std::string& rear_color_sensor_port = ""
            );
            inline void Lift(const bool wait = true, const int speed = _LIFT_SPEED) 
            {
                lifterMotor.run_to_abs_pos(_LIFT_POS, speed);
                ev3fast::sleep(0.2);
                if(wait) lifterMotor.wait_until_not_moving2();
            }
            inline void Down(const bool wait = true, const int speed = _LIFT_SPEED) 
            {
                lifterMotor.run_to_abs_pos(_DOWN_POS, -speed);
                ev3fast::sleep(0.2);
                if(wait) lifterMotor.wait_until_not_moving2();
            }
            ev3fast::LargeMotor lifterMotor;
        private:
            constexpr static int _LIFT_SPEED = 1000;
            constexpr static int _LIFT_POS = 250;
            constexpr static int _DOWN_POS = -30;

    };
}


#endif // !ROBOSPORTROBOT2_H
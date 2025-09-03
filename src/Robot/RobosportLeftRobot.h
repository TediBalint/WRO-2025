#ifndef ROBOSPORTLEFTROBOT_H
#define ROBOSPORTLEFTROBOT_H 

#include "Robot.h"
#include "EV3Fast/Devices/Motors/Largemotor.h"
#include "EV3Fast/Funcs.h"
#include <cmath>

namespace robot
{
    class RobosportLeftRobot : public Robot
    {
        public:
            RobosportLeftRobot
            (
                const std::string& left_motor_port, const std::string& right_motor_port,
                const std::string& large_motor_port,
                const std::string& left_color_sensor_port, const std::string& right_color_sensor_port,
                const std::string& gyro_sensor_port, const std::string& rear_color_sensor_port = ""
            );
            inline void Lift(const bool wait = true, const int position = _LIFT_POS, int speed = _LIFT_SPEED) 
            {
                lifterMotor.run_to_abs_pos(_LIFT_POS, speed, ev3fast::LargeMotor::STOP_ACTION_HOLD);
                if(wait)
                {
                    ev3fast::sleep(0.2);
                    lifterMotor.wait_until_not_moving2();
                }
                
            }
            inline void Down(const bool wait = true, const int speed = _LIFT_SPEED) 
            {
                lifterMotor.run_to_abs_pos(_DOWN_POS, -speed);
                if(wait)
                {
                    ev3fast::sleep(0.2);
                    lifterMotor.wait_until_not_moving2();
                    lifterMotor.reset_position();
                }
                // if(wait) lifterMotor.wait_until_not_moving2();
            }
            inline void RunLiftForTime(const int speed, const int time)
            {
                lifterMotor.run_timed(time, speed);
            }
            ev3fast::LargeMotor lifterMotor;
        private:
            constexpr static int _LIFT_SPEED = 1000;
            constexpr static int _LIFT_POS = 300;
            constexpr static int _LIFT_POS_FALSE = 80;
            constexpr static int _DOWN_POS = 0;
    };
}


#endif // !ROBOSPORTLEFTROBOT_H
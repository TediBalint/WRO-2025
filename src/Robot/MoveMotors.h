#ifndef MOVEMOTORS_H
#define MOVEMOTORS_H

#include <string>          
#include <utility>         
#include <cmath>            
#include "EV3Fast/Devices/Motors/MediumMotor.h"    

namespace robot
{
    class MoveMotors
    {
        public:
            static constexpr int SPEED_CACHE_SIZE = 10000;

            ev3fast::MediumMotor leftMotor;
            ev3fast::MediumMotor rightMotor;

            MoveMotors(const std::string& left_motor_port, const std::string& right_motor_port);
            void RunBothMotors(const int left_speed, const int right_speed);
            void RunBothMotors(std::pair<int, int> speeds);
            void RunBothMotorsTimed(const int speed, const int time_sp, const bool stop = true);
            void RunBothMotorsTimed2(const int speed, const int time_sp, const bool stop = true);
            void WaitUntilAbsSpeed(const int speed, const int offset = 5) const;
            
            void SetStopAction(const char* stop_action); 
            void StopBothMotors();
            void StopBothMotors(const char* stop_action);
            
            void SetRamp(const int left_ramp_up, const int right_ramp_up, const int left_ramp_down, const int right_ramp_down);
            void SetRamp(const int ramp_up, const int ramp_down);
            void ResetPosition();
            
            void SetPositionAngle(const int left_position_angle, const int right_position_angle);
            void SetPositionCm(const int left_position_cm, const int right_position_cm);

            void TurnAnglesLeft(int amount, int speed);

            inline int GetPositionSumAngle(){return leftMotor.get_position_angle() + rightMotor.get_position_angle();}
            inline double GetPositionSumCm(){return leftMotor.get_position_cm() + rightMotor.get_position_cm();}
            inline double GetAbsPositionSumCm(){return std::abs(leftMotor.get_position_cm()) + std::abs(rightMotor.get_position_cm());}

            inline int GetPositionDiffAngleAbs() {return std::abs(leftMotor.get_position_angle()) - std::abs(rightMotor.get_position_angle());}
            inline int GetPositionDiffAngle(){return leftMotor.get_position_angle() - rightMotor.get_position_angle();} // might have to * -1
            inline int GetPositionAvgAngle(){return (leftMotor.get_position_angle() + rightMotor.get_position_angle()) / 2;}
            inline double GetPositionAvgCm(){return (leftMotor.get_position_cm() + rightMotor.get_position_cm()) / 2;}

            inline int GetSpeedDiff(){return leftMotor.get_speed() - rightMotor.get_speed();} 
            inline int GetSpeedAvg(){return (leftMotor.get_speed() + rightMotor.get_speed()) / 2;}
            inline int GetSpeedAbsAvg(){return (std::abs(leftMotor.get_speed()) + std::abs(rightMotor.get_speed())) / 2;}
            inline bool IsMoving() {return leftMotor.is_moving() || rightMotor.is_moving();}
            
            
            inline void waitUntilNotMoving()
            {
                leftMotor.wait_until_not_moving();
                rightMotor.wait_until_not_moving();
            }
            inline void waitUntilNotMoving2()
            {
                leftMotor.wait_until_not_moving2();
                rightMotor.wait_until_not_moving2();
            }
            void PrintMotorSpeedInfo();
            void PrintMotorPositionInfo();

            void RunBothMotorsForCm(const int speed, const double distance_cm, const bool stop = true);
            
        protected:
            void SetTimeSp(const int time_sp);
            void SetSpeedSp(const int left_speed, const int right_speed);

    };
}

#endif // MOVEMOTORS_H
#pragma once

#include <cmath>

namespace robot
{

class Robot;

class TurnHandler
{
    public:
        TurnHandler(Robot& robot);
        virtual ~TurnHandler() = default;
        inline void TurnLeft(const int speed, const int degrees, const bool stop = true);
        inline void TurnRight(const int speed, const int degrees, const bool stop = true);
        inline void TurnToAngle(int speed, int target_angle, bool stop = true);

        inline void TurnToNextAngleLeft(const int speed, const int angle, const bool stop = true);
        inline void TurnToNextAngleRight(const int speed, const int angle, const bool stop = true);

    protected:

        // SPEED & DEGREES ARE BOTH POSITIVE, SIGN IS + FOR RIGHT - FOR LEFT
        virtual void turn_signed_degrees(const int speed, const int degrees, const int sign) = 0;
        void turn_degrees(int speed, int degrees, const bool stop);
        void turn_degrees_stop_false(const int speed, const int degrees, const int sign);
        inline void turn_to_next_angle(const int speed, const int round_angle, const bool stop);

        inline int get_target_angle(const int degrees, const int sign);
        inline int get_gyro_diff(const int target_angle, const int sign);

        int prepare(int& speed, int& degrees);
        Robot& _robot;

};

class TurnLinearSlow : public TurnHandler
{
    public:
        TurnLinearSlow(Robot& robot);
    protected:
        void turn_signed_degrees(const int speed, const int degrees, const int sign) override;

};

class TurnPid : public TurnHandler
{
    public:
        TurnPid(Robot& robot);
    protected:
        void turn_signed_degrees(const int speed, const int degrees, const int sign) override;
};

}

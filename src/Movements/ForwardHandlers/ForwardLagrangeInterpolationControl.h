#ifndef FORWARDLAGRANGEINTERPOLATIONCONTROL_H
#define FORWARDLAGRANGEINTERPOLATIONCONTROL_H

#include "ForwardProportionalControl.h"
#include "Robot/Robot.h"

namespace robot
{
    class ForwardLagrangeInterpolationControl : public ForwardProportionalControl
    {
        public:
            ForwardLagrangeInterpolationControl(Robot& robot);
    };
}

#endif // FORWARDLAGRANGEINTERPOLATIONCONTROL_H
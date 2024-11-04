namespace MathFunctions
{
    class ExponentialFunction : public FunctionHolder
    {
        public:
            ExponentialFunction(const double a);
            static ExponentialFunction From2PointsAbs(const int start_speed, const int max_speed, const double distance_cm);
    };
}
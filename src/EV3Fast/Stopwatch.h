namespace ev3fast
{
    class Stopwatch 
    {
        public:
            Stopwatch();

            void start();
            void stop();
            void reset();
            double elapsedSeconds() const;

        private:
            bool running;
            std::chrono::time_point<std::chrono::steady_clock> startTime;
            std::chrono::duration<double> elapsed;
    };
}
#ifndef CAMERA_PROCESSOR_H
#define CAMERA_PROCESSOR_H

#include <pthread.h>
#include <vector>
#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2CameraObject.h"
#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2Camera.h"
#include <string>

namespace robot
{
    enum PurpleDecision 
    {
        TopLeft,
        TopRight,
        BotLeft,
        BotRight,
        None
    };

    class CameraProcessor 
    {
        public:
            CameraProcessor(ev3fast::Pixy2Camera& camera_ref);
            ~CameraProcessor();

            void Start();
            void Stop();
            void ResetAttr();
            std::string GetDataString() const;

            PurpleDecision GetDecision() const;
            void Calib(); // have ball

        private:
            static void* thread_entry(void* arg);
            void run();
            void load_calib();
            

            pthread_t camera_thread;
            volatile bool running; 

            PurpleDecision decision;

            std::vector<ev3fast::Pixy2CameraObject> vector_buffer;
            ev3fast::Pixy2Camera& camera; 

            int left_count = 0;
            int right_count = 0;
            int purple_count = 0;
            int loop_count = 0;
            int left_sum = 0;
            int right_sum = 0;

            constexpr static int _PURPLE_SIGMAP = 1;
            constexpr static int _MAX_PIXY_BLOCKS = 20;
            constexpr static int _DECISION_THRESHOLD = 10;

            std::vector<std::pair<int, int>> calib_cords;            

            // ai crap
            const std::vector<std::pair<int,int>> interaction_indices = {{0,1}, {2,3}};
            const std::vector<int> squared_indices = {4};

            // test weights
            const std::vector<double> mean = {4.910000, 4.210000, 1.890000, 1.960000, 25.690000, 24.830000};
            const std::vector<double> stddev = {2.871296, 2.900000, 1.384583, 1.441940, 14.243691, 14.051173};
            const std::vector<double> weights_linear = {2.803183, 0.132196, 1.430892, 0.223856, 1.382872, -0.288851, -0.079131, 0.424715, -0.261301, 0.333921, 0.033685, -0.141698, 0.178043, 0.155200, 0.282447, 0.320915, -0.244241, 0.229457, -0.175064, -0.216409, -0.170834};
            const std::vector<double> weights_interaction = {};
            const std::vector<double> weights_squared = {2.803183, 0.132196, 1.430892, 0.223856, 1.382872, -0.288851, 0.018750, -0.026114, -0.061096, 0.185818, -0.343109, 0.182159};
            const double bias = -0.366785;
    };




}

#endif

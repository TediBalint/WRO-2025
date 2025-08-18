#ifndef CAMERA_PROCESSOR_H
#define CAMERA_PROCESSOR_H

#include <pthread.h>
#include <vector>
#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2CameraObject.h"
#include "EV3Fast/Devices/I2CSensors/Pixy2Camera/Pixy2Camera.h"

namespace robot
{
    enum PurpleDecision {
        Undecided,
        Left,
        Right
    };

    class CameraProcessor {
    public:
        CameraProcessor(ev3fast::Pixy2Camera& camera_ref);
        ~CameraProcessor();

        void Start();
        void Stop();

        PurpleDecision GetDecision() const;

    private:
        static void* ThreadEntry(void* arg);
        void Run();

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
    };




}

#endif

#include "CameraProcessor.h"
#include "EV3Fast/Funcs.h"

namespace robot
{

    CameraProcessor::CameraProcessor(ev3fast::Pixy2Camera& camera_ref)
        : camera(camera_ref), running(false),
        decision(Undecided),
        left_count(0),
        right_count(0)
    {}

    CameraProcessor::~CameraProcessor() {
        Stop();
    }

    void CameraProcessor::Start() {
        if (!running) {
            running = true;
            pthread_create(&camera_thread, NULL, CameraProcessor::ThreadEntry, this);
        }
    }

    void CameraProcessor::Stop() {
        if (running) {
            running = false;
            pthread_join(camera_thread, NULL);
        }
    }

    PurpleDecision CameraProcessor::GetDecision() const {
        // ezt kell még
        return decision;
    }

    void* CameraProcessor::ThreadEntry(void* arg) {
        ((CameraProcessor*)arg)->Run();
        return NULL;
    }

    void CameraProcessor::Run() {
        const int middle = camera.GetResolution().first/2;

        PurpleDecision decision = PurpleDecision::Undecided;

        while(running)
        {
            loop_count++;
            ev3fast::sleep(0.3);
            camera.ReadCameraObjects(_PURPLE_SIGMAP, _MAX_PIXY_BLOCKS, vector_buffer, true);
            if(vector_buffer.size() == 0) continue;
            purple_count++;
            int local_left = 0, local_right = 0;
            for(const ev3fast::Pixy2CameraObject& obj : vector_buffer)
            {
                if(obj.position.first < middle) local_left++;
                else local_right++;
            }

            if(local_left > local_right)
            {
                left_count++;
                left_sum++;
                right_count = 0;
            } 
            else
            {
                right_count++;
                right_sum++;
                left_count = 0;
            }
            if(left_count >= _DECISION_THRESHOLD) decision = PurpleDecision::Left;
            else if(right_count >= _DECISION_THRESHOLD) decision = PurpleDecision::Right;

        } 
    }


}
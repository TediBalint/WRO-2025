#include "CameraProcessor.h"
#include "EV3Fast/Funcs.h"
#include <sstream>
#include <cmath>

namespace robot
{

    CameraProcessor::CameraProcessor(ev3fast::Pixy2Camera& camera_ref)
        : camera(camera_ref), running(false),
        decision(None),
        left_count(0),
        right_count(0)
    {}

    CameraProcessor::~CameraProcessor() {
        Stop();
    }

    void CameraProcessor::Start() {
        if (!running) {
            running = true;
            pthread_create(&camera_thread, NULL, CameraProcessor::thread_entry, this);
        }
    }

    void CameraProcessor::Stop() {
        if (running) {
            running = false;
            pthread_join(camera_thread, NULL);
        }
    }

    PurpleDecision CameraProcessor::GetDecision() const 
    {
        std::vector<double> x = { 
            (left_count - mean[0]) / stddev[0],
            (right_count - mean[1]) / stddev[1],
            (purple_count - mean[2]) / stddev[2],
            (loop_count - mean[3]) / stddev[3],
            (left_sum - mean[4]) / stddev[4],
            (right_sum - mean[5]) / stddev[5]
        };

        double z = bias;
        for (int i = 0; i < x.size(); ++i)
            z += x[i] * weights_linear[i];

        for (int i = 0; i < interaction_indices.size(); ++i)
            z += x[interaction_indices[i].first] * x[interaction_indices[i].second] * weights_interaction[i];

        for (int i = 0; i < squared_indices.size(); ++i)
            z += x[squared_indices[i]] * x[squared_indices[i]] * weights_squared[i];

        if (purple_count > 3 && loop_count < 2) z += 0.2;
        if (left_count == 0 && right_count == 0) z -= 0.1;

        double prob = 1.0 / (1.0 + std::exp(-z));

        return (prob >= 0.5) ? PurpleDecision::TopLeft : PurpleDecision::TopRight;
    }

    void CameraProcessor::Calib()
    {
    }

    void* CameraProcessor::thread_entry(void* arg) {
        ((CameraProcessor*)arg)->run();
        return NULL;
    }

    void CameraProcessor::run() {
        const int middle = camera.GetResolution().first/2;

        PurpleDecision decision = PurpleDecision::None;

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
            if(left_count >= _DECISION_THRESHOLD) decision = PurpleDecision::TopLeft;
            else if(right_count >= _DECISION_THRESHOLD) decision = PurpleDecision::TopRight;

        } 
    }

    void CameraProcessor::ResetAttr()
    {
        left_count = 0;
        right_count = 0;
        purple_count = 0;
        loop_count = 0;
        left_sum = 0;
        right_sum = 0;
    }
    std::string CameraProcessor::GetDataString() const
    {
        std::ostringstream oss;
        oss << left_count << ";"
        << right_count << ";"
        << purple_count << ";"
        << loop_count << ";"
        << left_sum << ";"
        << right_sum;

        return oss.str();
    }
}
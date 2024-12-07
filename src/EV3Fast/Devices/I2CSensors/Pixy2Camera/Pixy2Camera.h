#ifndef PIXY2CAMERA_H
#define PIXY2CAMERA_H

#include "EV3Fast/Devices/I2CSensor.h"
#include "EV3Fast/Color/Color.h"
#include "Pixy2CameraObject.h"
#include <string>
#include "Pixy2Structs.h"
#include <utility>

namespace ev3fast
{
    class Pixy2Camera : public I2CSensor, public Pixy2Structs
    {
        public:
            Pixy2Camera(const int input_port);
            std::string GetFirmwareVersion();
            std::pair<int, int> GetResolution();
            void SetBrightness(const uint8_t brightness);
            void SetServos(const uint16_t s0, const uint16_t s1);
            void SetLED(const uint8_t r, const uint8_t g, const uint8_t b);
            void SetLamp(const uint8_t upper_value, const uint8_t lower_value);
            const uint8_t GetFPS();
            void SetMode(const uint8_t mode);
            void SetNextTurn(const uint8_t angle);
            void SetDefaultTurn(const uint8_t angle);
            void SetVector(const uint8_t vector_index_value);
            void ReverseVector();
            Color GetColor(const uint16_t x, const uint16_t y, const bool saturate_value);
            Pixy2CameraObject GetCameraObject(const uint8_t sigmap, const uint8_t max_blocks);
            void ReadCameraObjects(const uint8_t sigmap, const uint8_t max_blocks, std::vector<Pixy2CameraObject>& vector_buffer, const bool clear_buffer = true);
            void ReadAllCameraObjects(std::vector<Pixy2CameraObject>& vector_buffer, const bool clear_buffer = true);
            static uint8_t GetSigmapFromVector(const std::vector<int> signatures);
        private:
            const size_t get_block_payload_length(const uint8_t sigmap, const uint8_t max_blocks);

            constexpr static int _PORT_I2C_OFFSET = 2;
            constexpr static uint8_t _ADDRESS = 0x54;
            constexpr static double _MAX_ERROR_PERCENT = 0.25;
    };
}

#endif // !PIXY2CAMERA_H
#include "Pixy2Camera.h"
#include "EV3Fast/Funcs.h"
#include <iostream>
#include <vector>

#define BLOCK_SIZE 14
#define BLOCK_PAYLOAD_START 2
#define REGISTER_ADDRESS 0

namespace ev3fast
{


    Pixy2Camera::Pixy2Camera(const int input_port)
    : I2CSensor(input_port + _PORT_I2C_OFFSET, _ADDRESS), Pixy2Structs()
    {
    }
    std::string Pixy2Camera::GetFirmwareVersion()
    {
        write_i2c_block_data(REGISTER_ADDRESS, _get_version_request);
        read_i2c_block_data(REGISTER_ADDRESS, _get_version_response);
        return std::to_string(_get_version_response.firmwareMajor) + "." + std::to_string(_get_version_response.firmwareMinor);
    }

    std::pair<int, int> Pixy2Camera::GetResolution()
    {
        write_i2c_block_data(REGISTER_ADDRESS, _get_resolution_request);
        read_i2c_block_data(REGISTER_ADDRESS, _get_resolution_response);
        return std::pair<int, int>(_get_resolution_response.frameWidth, _get_resolution_response.frameHeight);
    }
    void Pixy2Camera::SetBrightness(const uint8_t brightness)
    {
        _set_brightness_request.brightness = brightness;
        write_i2c_block_data(REGISTER_ADDRESS, _set_brightness_request);
    }
    void Pixy2Camera::SetServos(const uint16_t s0, const uint16_t s1)
    {
        _set_servos_request.s0 = s0;
        _set_servos_request.s1 = s1;
        write_i2c_block_data(REGISTER_ADDRESS, _set_servos_request);
    }
    void Pixy2Camera::SetLED(const uint8_t r, const uint8_t g, const uint8_t b)
    {
        _set_led_request.r = r;
        _set_led_request.b = b;
        _set_led_request.g = g;
        write_i2c_block_data(REGISTER_ADDRESS, _set_led_request);
    }
    void Pixy2Camera::SetLamp(const uint8_t upper_value, const uint8_t lower_value)
    {
        _set_lamp_request.upper = upper_value;
        _set_lamp_request.lower = lower_value;
        write_i2c_block_data(REGISTER_ADDRESS, _set_lamp_request);
    }
    const uint8_t Pixy2Camera::GetFPS()
    {
        write_i2c_block_data(REGISTER_ADDRESS, _get_fps_request);
        read_i2c_block_data(REGISTER_ADDRESS, _get_fps_response);
        return _get_fps_response.fps;
    }
    void Pixy2Camera::SetMode(const uint8_t mode)
    {
        _set_mode_request.mode = mode;
        write_i2c_block_data(REGISTER_ADDRESS, _set_mode_request);
    }
    void Pixy2Camera::SetNextTurn(const uint8_t angle)
    {
        _set_next_turn_request.angle = angle;
        write_i2c_block_data(REGISTER_ADDRESS, _set_next_turn_request);
    }
    void Pixy2Camera::SetDefaultTurn(const uint8_t angle)
    {
        _set_default_turn_request.angle = angle;
        write_i2c_block_data(REGISTER_ADDRESS, _set_default_turn_request);
    }
    void Pixy2Camera::SetVector(const uint8_t vector_index_value)
    {
        _set_vector_request.vectorIndex = vector_index_value;
        write_i2c_block_data(REGISTER_ADDRESS, _set_vector_request);
    }
    void Pixy2Camera::ReverseVector()
    {
        write_i2c_block_data(REGISTER_ADDRESS, _reverse_vector_request);
    }
    Color Pixy2Camera::GetColor(const uint16_t x, const uint16_t y, const bool saturate_value)
    {
        _get_rgb_request.x = x;
        _get_rgb_request.y = y;
        _get_rgb_request.saturate = saturate_value;
        write_i2c_block_data(REGISTER_ADDRESS, _get_rgb_request);
        read_i2c_block_data(REGISTER_ADDRESS, _get_rgb_response);
        return Color(_get_rgb_response.red, _get_rgb_response.green, _get_rgb_response.blue);
    }
    Pixy2CameraObject Pixy2Camera::GetCameraObject(const uint8_t sigmap, const uint8_t max_blocks)
    {
        _get_blocks_request.sigmap = sigmap;
        _get_blocks_request.maxBlocks = max_blocks;
        write_i2c_block_data(REGISTER_ADDRESS, _get_blocks_request);
        read_i2c_block_data(REGISTER_ADDRESS, _get_blocks_response);
        return Pixy2CameraObject(_get_blocks_response); 
    }
    void Pixy2Camera::ReadCameraObjects(const uint8_t sigmap, const uint8_t max_blocks, std::vector<Pixy2CameraObject>& vector_buffer, const bool clear_buffer)
    {
       
        size_t length = get_block_payload_length(sigmap, max_blocks);

        if(length < BLOCK_SIZE) return;
        if(clear_buffer) vector_buffer.clear();

        uint8_t data[length];
        read_data(data, length);
        length /= BLOCK_SIZE;

        int errors = 0;
        for(int i = 0; i < length; i++)
        {
            Pixy2CameraObject obj(data + BLOCK_SIZE * i + BLOCK_PAYLOAD_START);
            
            if(obj.IsValid()) vector_buffer.push_back(obj);
            else if(++errors >= length * _MAX_ERROR_PERCENT) 
            {
                vector_buffer.clear();
                break;
            }
        }
    }

    void Pixy2Camera::ReadAllCameraObjects(std::vector<Pixy2CameraObject> &vector_buffer,  const bool clear_buffer)
    {
        ReadCameraObjects(255, 255, vector_buffer, clear_buffer);
    }

    uint8_t Pixy2Camera::GetSigmapFromVector(const std::vector<int> signatures)
    {
        uint8_t sigmap = 0;
        for (int sig : signatures) 
        {
            if (sig >= 1 && sig <= 7) 
            {
                sigmap |= (1 << (sig - 1));
            } 
            else if (sig == 8) 
            {
                sigmap |= 0x80;
            }
        }
        return sigmap;
    }

    const size_t Pixy2Camera::get_block_payload_length(const uint8_t sigmap, const uint8_t max_blocks)
    {
        _get_blocks_request.sigmap = sigmap;
        _get_blocks_request.maxBlocks = max_blocks;
        write_i2c_block_data(REGISTER_ADDRESS, _get_blocks_request);
        read_i2c_block_data(REGISTER_ADDRESS, _header_response);
        size_t length = _header_response.payloadLength;
        return length;
    }
}
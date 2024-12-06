#include "Pixy2Camera.h"
#include "EV3Fast/Funcs.h"
#include <iostream>
#include <vector>

namespace ev3fast
{

    Pixy2Camera::Pixy2Camera(const int input_port)
    : I2CSensor(input_port + _PORT_I2C_OFFSET, _ADDRESS), Pixy2Structs()
    {
    }
    std::string Pixy2Camera::GetFirmwareVersion()
    {
        write_i2c_block_data(0, _get_version_request);
        read_i2c_block_data(0, _get_version_response);
        return std::to_string(_get_version_response.firmwareMajor) + "." + std::to_string(_get_version_response.firmwareMinor);
    }

    std::pair<int, int> Pixy2Camera::GetResolution()
    {
        write_i2c_block_data(0, _get_resolution_request);
        read_i2c_block_data(0, _get_resolution_response);
        return std::pair<int, int>(_get_resolution_response.frameWidth, _get_resolution_response.frameHeight);
    }
    void Pixy2Camera::SetBrightness(const uint8_t brightness)
    {
        _set_brightness_request.brightness = brightness;
        write_i2c_block_data(0, _set_brightness_request);
    }
    void Pixy2Camera::SetServos(const uint16_t s0, const uint16_t s1)
    {
        _set_servos_request.s0 = s0;
        _set_servos_request.s1 = s1;
        write_i2c_block_data(0, _set_servos_request);
    }
    void Pixy2Camera::SetLED(const uint8_t r, const uint8_t g, const uint8_t b)
    {
        _set_led_request.r = r;
        _set_led_request.b = b;
        _set_led_request.g = g;
        write_i2c_block_data(0, _set_led_request);
    }
    void Pixy2Camera::SetLamp(const uint8_t upper_value, const uint8_t lower_value)
    {
        _set_lamp_request.upper = upper_value;
        _set_lamp_request.lower = lower_value;
        write_i2c_block_data(0, _set_lamp_request);
    }
    const uint8_t Pixy2Camera::GetFPS()
    {
        write_i2c_block_data(0, _get_fps_request);
        read_i2c_block_data(0, _get_fps_response);
        return _get_fps_response.fps;
    }
    void Pixy2Camera::SetMode(const uint8_t mode)
    {
        _set_mode_request.mode = mode;
        write_i2c_block_data(0, _set_mode_request);
    }
    void Pixy2Camera::SetNextTurn(const uint8_t angle)
    {
        _set_next_turn_request.angle = angle;
        write_i2c_block_data(0, _set_next_turn_request);
    }
    void Pixy2Camera::SetDefualtTurn(const uint8_t angle)
    {
        _set_default_turn_request.angle = angle;
        write_i2c_block_data(0, _set_default_turn_request);
    }
    void Pixy2Camera::SetVector(const uint8_t vector_index_value)
    {
        _set_vector_request.vectorIndex = vector_index_value;
        write_i2c_block_data(0, _set_vector_request);
    }
    void Pixy2Camera::ReverseVector()
    {
        write_i2c_block_data(0, _reverse_vector_request);
    }
    Color Pixy2Camera::GetColor(const uint16_t x, const uint16_t y, const bool saturate_value)
    {
        _get_rgb_request.x = x;
        _get_rgb_request.y = y;
        _get_rgb_request.saturate = saturate_value;
        write_i2c_block_data(0, _get_rgb_request);
        read_i2c_block_data(0, _get_rgb_response);
        return Color(_get_rgb_response.red, _get_rgb_response.green, _get_rgb_response.blue);
    }
    GetBlocksResponse Pixy2Camera::GetBlockResponse(const uint8_t sigmap, const uint8_t max_blocks)
    {
        _get_blocks_request.sigmap = sigmap;
        _get_blocks_request.maxBlocks = max_blocks;
        std::cerr << std::to_string(_get_blocks_request.sync) << " " << std::to_string(_get_blocks_request.packetType) << " " << std::to_string(_get_blocks_request.payloadLength) << " " << std::to_string(_get_blocks_request.sigmap) << " " << std::to_string(_get_blocks_request.maxBlocks) << std::endl;
        write_i2c_block_data(0, _get_blocks_request);
        read_i2c_block_data(0, _get_blocks_response);
        std::cerr << std::to_string(_get_blocks_response.sync) << " " << std::to_string(_get_blocks_response.packetType) << " " << std::to_string(_get_blocks_response.payloadLength) << " " << std::to_string(_get_blocks_response.checksum) << " " << std::to_string(_get_blocks_response.signature)  << " " << std::to_string(_get_blocks_response.xCenter) << " " << std::to_string(_get_blocks_response.yCenter) << " " << std::to_string(_get_blocks_response.width) << " " << std::to_string(_get_blocks_response.height) << " " << std::to_string(_get_blocks_response.angle) << " " << std::to_string(_get_blocks_response.trackingIndex) << " " << std::to_string(_get_blocks_response.age) << std::endl;
        return _get_blocks_response;
    }
}
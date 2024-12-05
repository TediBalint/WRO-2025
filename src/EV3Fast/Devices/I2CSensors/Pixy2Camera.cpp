#include "Pixy2Camera.h"
#include "EV3Fast/Funcs.h"
#include <iostream>

namespace ev3fast
{
    Pixy2Camera::Pixy2Camera(const int input_port)
    : I2CSensor(input_port+2, 0x54)
    {
    }
    std::vector<int> Pixy2Camera::GetScaledPositionOfSig(const uint8_t sig)
    {
        uint8_t* data = get_data_of_sig(sig);
        std::vector<int> output = 
        {
            data[9] * 256 + data[8], // x
            data[11] * 256 + data[10], // y
            data[13] * 256 + data[12], // w
            data[15] * 256 + data[14] // h   
        };
        scale_vector(output);
        return {output};
    }
    std::string Pixy2Camera::GetFirmwareVersion()
    {
        std::vector<uint8_t> data = {174, 193, 14, 0};
        write_i2c_block_data(0, data);
        uint8_t block[13];
        read_i2c_block_data(0, block, sizeof(block));
        return std::to_string(block[8]) + "." + std::to_string(block[9]);
    }
    void Pixy2Camera::PrintColor(const uint8_t x, const uint8_t y) // rossz
    {
        std::vector<uint8_t> data = {174, 193, 112, 5, 0, x, 0, y, 0};
        write_i2c_block_data(0, data);
        uint8_t block[8];
        read_i2c_block_data(0, block, sizeof(block));
        for (int i = 0; i < 8; i++)
        {
            std::cerr << std::to_string(block[i]) << " ";
        }
        std::cerr << std::endl;
        
    }
    uint8_t *Pixy2Camera::get_data_of_sig(const uint8_t sig)
    {
        std::vector<uint8_t> data = {174, 193, 32, 2, sig, 1};
        write_i2c_block_data(0, data);
        uint8_t block[20];
        read_i2c_block_data(0, block, sizeof(block));
    }

    void Pixy2Camera::scale_vector(std::vector<int> &inputVec)
    {
        for (int& value : inputVec) 
        {
            value *= scalar; 
        }
    }
}
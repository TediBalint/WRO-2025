#include "I2CSensor.h"
#include <iostream>
#include <fcntl.h>
#include <unistd.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <cstring>
#include "EV3Fast/Funcs.h"


namespace ev3fast
{
    I2CSensor::I2CSensor(const int input_port, const uint8_t address)
    :  _i2c_device(("/dev/i2c-" + std::to_string(input_port)).c_str()), _i2c_address(address)
    {
        open_connection();
    }
    I2CSensor::~I2CSensor()
    {
        close_connection();
    }
    void I2CSensor::write_i2c_block_data(uint8_t reg, const std::vector<uint8_t> &data)
    {
        std::vector<uint8_t> buffer;
        buffer.push_back(reg);
        buffer.insert(buffer.end(), data.begin(), data.end());
        write_command(buffer.data(), buffer.size());
    }
    void I2CSensor::read_i2c_block_data(uint8_t reg, uint8_t *buffer, size_t length)
    {
        write_command(&reg, 0);
        read_data(buffer, length);
    }
    void I2CSensor::write_command(uint8_t command[], size_t length)
    {
        write(_i2c_fd, command, length);
    }
    void I2CSensor::read_data(uint8_t *buffer, size_t length)
    {
        read(_i2c_fd, buffer, length);
    }
    void I2CSensor::open_connection()
    {
        _i2c_fd = open(_i2c_device, O_RDWR);
        if(_i2c_fd < 0)
        {
            throw std::runtime_error("Unable to open I2C device.");
        }
        sleep(0.5);
        if(ioctl(_i2c_fd, I2C_SLAVE, _i2c_address) < 0)
        {
            close(_i2c_fd);
            throw std::runtime_error("Unable to set I2C address.");
        }
    }
    void I2CSensor::close_connection()
    {
        if(_i2c_fd >= 0)
        {
            close(_i2c_fd);
            _i2c_fd = -1;
        }
    }
}

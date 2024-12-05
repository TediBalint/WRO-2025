#ifndef I2CSENSOR_H
#define I2CSENSOR_H

#include <cstdint>
#include <string>
#include <vector>

namespace ev3fast
{
    class I2CSensor
    {
        public:
            I2CSensor(const int input_port, uint8_t address);
            ~I2CSensor();

        protected:
            void write_i2c_block_data(uint8_t reg, const std::vector<uint8_t>& data);
            void read_i2c_block_data(uint8_t reg, uint8_t* buffer, size_t length);

            void write_command(uint8_t command[], size_t length);
            void read_data(uint8_t* buffer, size_t length);

        private:
            int _i2c_fd;
            const char* _i2c_device;
            uint8_t _i2c_address;

            void open_connection();
            void close_connection();
    };
}

#endif // !I2CSENSOR_H
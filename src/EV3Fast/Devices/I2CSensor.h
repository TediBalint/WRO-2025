#ifndef I2CSENSOR_H
#define I2CSENSOR_H

#include <cstdint>
#include <string>
#include <vector>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

namespace ev3fast
{
    class I2CSensor
    {
        public:
            I2CSensor(const int input_port, uint8_t address);
            ~I2CSensor();

        protected:
           
            inline void write_command(uint8_t command[], size_t length)
            {
                write(_i2c_fd, command, length);
            }
            template <typename T>
            inline void read_data(T& data)
            {
                pread(_i2c_fd, &data, sizeof(T), 0);
            }
            inline void read_data(uint8_t* data, size_t length)
            {
                pread(_i2c_fd, data, length, 0);
            }

            template <typename T>
            inline void read_i2c_block_data(uint8_t reg, T& data)
            {
                write_command(&reg, 1);
                read_data(data);
            }
            
            template <typename T>
            inline void write_i2c_block_data(uint8_t reg, const T& data)
            {
                uint8_t buffer[1 + sizeof(T)];
                buffer[0] = reg;
                std::memcpy(&buffer[1], &data, sizeof(T));
                write_command(buffer, sizeof(buffer));
            }

        private:
            int _i2c_fd;
            const char* _i2c_device;
            uint8_t _i2c_address;

            void open_connection();
            void close_connection();
    };
}

#endif // !I2CSENSOR_H
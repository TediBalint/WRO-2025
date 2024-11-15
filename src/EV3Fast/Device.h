#ifndef DEVICE_H
#define DEVICE_H

#include <map>
#include <string>
#include <set>
#include <stdexcept> 
#include <fstream>   
#include <iostream>  
#include <unistd.h>  
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>  
#include <cstring>   
#include <cstdio>    
#include <dirent.h>  

namespace ev3fast
{
    class Device 
    {
        public:
            Device(const std::string& port, const std::string& dir_base, const std::string& driver_name);
            Device(const std::string& name, const std::string& dir_base, const std::string& driver_name, const std::map<std::string, std::set<std::string>> &match);
            Device(const std::string& directory, const std::string& driver_name);
            virtual ~Device();
        protected:
            std::string _DIRECTORY_BASE;
            std::string _DRIVER_NAME;

            int open_fd(const std::string& name, const int flag);

            virtual void pre_read();
            std::string get_pre_read_string(const std::string& attr_name) const;
            int get_pre_read_int(const std::string& attr_name) const;

            inline void write_c_string(const int fd, const char* c_string){write(fd, c_string, strlen(c_string));}
        
            std::string readString(int fd, size_t size, int startByte = 0) const;
            char* read_c_string(int fd, size_t size, int startByte = 0) const;

            std::string _directory;

            std::string _address;
            std::string _driver_name;   

            bool _is_openable = true;
        private:
            
            void connect(const std::string &dir, const std::string &pattern, const std::map<std::string, std::set<std::string>> &match) noexcept;
            void connect(const std::string& port);
    };

}

#endif // DEVICE_H
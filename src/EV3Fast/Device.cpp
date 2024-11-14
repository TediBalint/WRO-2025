#include "Device.h"
#include "Funcs.h"

namespace ev3fast
{

    Device::Device(const std::string& port, const std::string& dir_base, const std::string& driver_name)
    : _DIRECTORY_BASE(dir_base),  
        _DRIVER_NAME(driver_name)
    {
        connect(port);
        if (_is_openable)
        {
            pre_read();
        }
    }
    Device::Device(const std::string& name, const std::string& dir_base, const std::string& driver_name, const std::map<std::string, std::set<std::string>> &match)
        : 
        _DIRECTORY_BASE(dir_base),  
        _DRIVER_NAME(driver_name)
    {
        connect(_DIRECTORY_BASE, name, match);
    }
    Device::Device(const std::string &directory, const std::string &driver_name) : 
    _directory(directory),
    _DRIVER_NAME(driver_name)
    {}
    Device::~Device()
    {
    }
    void Device::connect(const std::string &port)
    {
        for (int i = 0; i < 10; i++)
        {
            std::string directory = _DIRECTORY_BASE + std::to_string(i) + '/';
            if(!port.empty())
            {
                try
                {
                    if (get_file_content(directory + "address").find(port) != std::string::npos)
                    {
                        _directory = directory;
                        break;
                    }
                }
                catch (const std::exception& e) 
                {  
                    std::cerr << "Exception caught: " << e.what() << std::endl;
                }                
            }
            else
            {
                // could implement getting sensor based on driver_name
                fprintf(stderr, "WARNING: Port not set for a sensor\n");
                _is_openable = false;
                break;
                // throw std::runtime_error("Port not set for a sensor");
            }
        }
    }
    void Device::connect(const std::string &dir,const std::string &pattern,const std::map<std::string, std::set<std::string>> &match) noexcept
    {
        using namespace std;

        const size_t pattern_length = pattern.length();

        struct dirent *dp;
        DIR *dfd;

        if ((dfd = opendir(dir.c_str())) != nullptr) {
            while ((dp = readdir(dfd)) != nullptr) {
                if (strncmp(dp->d_name, pattern.c_str(), pattern_length)==0) {
                    try {
                        _directory = dir + dp->d_name + '/';
                        bool bMatch = true;
                        for (auto &m : match) {
                            const auto &attribute = m.first;
                            const auto &matches   = m.second;
                            
                            const auto strValue   = get_file_content(attribute);
                            

                            if (!matches.empty() && !matches.begin()->empty() &&
                                    (matches.find(strValue) == matches.end()))
                            {
                                bMatch = false;
                                break;
                            }
                        }

                        if (bMatch) {
                            closedir(dfd);
                            return;
                        }
                        
                    } 
                    catch (const std::exception& e) 
                    {  
                        std::cerr << "Exception caught: " << e.what() << std::endl;
                    } 

                    // _directory.clear();
                }
            }
            // fprintf(stderr, "1");
            closedir(dfd);
            // fprintf(stderr, "2");

        }
    }
    int Device::open_fd(const std::string &name, const int flag)
    {
        return open((_directory + name).c_str(), flag);
    }
    void Device::pre_read()
    {
        _address = get_pre_read_string("address");
        _driver_name = get_pre_read_string("driver_name");
    }
    std::string Device::get_pre_read_string(const std::string& attr_name) const
    {
        std::string line;
        std::ifstream _stream(_directory + attr_name);  
        std::getline(_stream, line);
        _stream.close();
        return rstrip(line);
    }
    int Device::get_pre_read_int(const std::string &attr_name) const
    {
        std::string value = get_pre_read_string(attr_name);
        if(value.empty())
        {
            return 0;
        }
        return std::stoi(value);
    }


    std::string Device::readString(int fd, size_t size, int startByte) const
    {
        char* buffer = new char[size + 1];
        ssize_t bytesRead = pread(fd, buffer, size, startByte);
        if (bytesRead < 0) {
            delete[] buffer;
            return "1000000"; // could check error instead but this is quicker
        }
        buffer[bytesRead] = '\0';  // Null-terminate the string
        std::string result(buffer);
        delete[] buffer;
        return result;
    }
    char* Device::read_c_string(int fd, size_t size, int startByte) const
    {
        char* buffer = new char[size];
        pread(fd, buffer, size, startByte);
        return buffer;
    }

}
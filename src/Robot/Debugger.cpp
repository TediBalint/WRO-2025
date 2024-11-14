#include "Debugger.h"
#include <iostream>       
#include <unistd.h> 
    
namespace robot
{
    Debugger::Debugger()
    {
        ensure_log_dir();
        _log_dir_path = get_log_dir_path();
        _log_file_path = _log_dir_path + LOG_FILE_NAME;
        EnsureDir(_log_dir_path);
        open_file();
        DebugText("Log Started\n");
    }
    Debugger::Debugger(const std::string& log_dir_path, const std::string &file_name) 
    : _log_dir_path(log_dir_path), _log_file_path(log_dir_path + "/" + file_name)
    {
        ensure_log_dir();
        EnsureDir(_log_dir_path);
        open_file();
        DebugText("Log Started\n");
    }
    Debugger::~Debugger()
    {
        if(!_cache.empty())
        {
            DebugCachedText();
        }
        if (out_file.is_open())
        {
            out_file.close();
        }
    }
    void Debugger::DebugText(const std::string &text)
    {
        if (!out_file.is_open()) 
        {
            open_file();
        }
        out_file << text;

        out_file.close();
    }
    void Debugger::CacheText(const std::string &text)
    {
        _cache += text;
        if(text.length() > MAX_CACHE_SIZE)
        {
            DebugCachedText();
        }
    }
    std::string Debugger::DebugCachedText()
    {
        std::string tmp = _cache;
        DebugText(_cache);
        _cache = "";
        return tmp;
    }
    void Debugger::EnsureDir(const std::string &dir_name)
    {
        if (!directory_exists(dir_name)) 
        {
            mkdir(dir_name.c_str(), 0777);
        }
    }
    void Debugger::EnsureDir(const char *dir_name)
    {
        if (!directory_exists(dir_name)) 
        {
            mkdir(dir_name, 0777);
        }
    }
    void Debugger::ensure_log_dir()
    {
        EnsureDir(LOG_DIR);
    }
    bool Debugger::directory_exists(const std::string &path)
    {
        struct stat info;
        if (stat(path.c_str(), &info) != 0) {
            return false;
        } else if (info.st_mode & S_IFDIR) {
            return true;
        }
        return false;
    }
    bool Debugger::directory_exists(const char* path)
    {
        struct stat info;
        if (stat(path, &info) != 0) {
            return false;
        } else if (info.st_mode & S_IFDIR) {
            return true;
        }
        return false;
    }
    std::string Debugger::get_log_dir_path() const
    {
        std::vector<std::string> logFiles;
        DIR *dir;
        struct dirent *ent;
        if ((dir = opendir(LOG_DIR)) != nullptr) 
        {
            while ((ent = readdir(dir)) != nullptr) 
            {
                if (strncmp(ent->d_name, "log_", 4) == 0) 
                {
                    logFiles.push_back(ent->d_name);
                }
            }
            closedir(dir);
        } 
        else 
        {
            perror("Could not open directory");
            return "";
        }

        int i = 1;
        if (!logFiles.empty()) 
        {
            sort(logFiles.begin(), logFiles.end());
            std::string lastLogFile = logFiles.back();
            i = stoi(lastLogFile.substr(4, 3)) + 1;
        }
        std::string logDirName = std::string(LOG_DIR) + "/log_" + std::to_string(i).insert(0, 3 - std::to_string(i).length(), '0');

        return logDirName;
    }
    void Debugger::open_file()
    {
        out_file.open(_log_file_path, std::ios::out | std::ios::app);
        if (!out_file) 
        {
            fprintf(stderr, "Error opening file for logging: %s\n", _log_file_path.c_str());
        }
    }
}
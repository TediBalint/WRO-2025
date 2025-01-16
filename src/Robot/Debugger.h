#ifndef DEBUGGER_H
#define DEBUGGER_H

#include <string>      
#include <vector>      
#include <fstream>     
#include <sys/stat.h>  
#include <dirent.h>    
#include <cstring>     
#include <algorithm>   
#include <cstdio>          
#include "EV3Fast/Button.h"        
#include "EV3Fast/Display/Lcd.h"           

namespace robot
{
    class Debugger
    {
        public:
            Debugger();
            Debugger(const std::string& log_dir_path, const std::string &file_name);
            virtual ~Debugger();
            void DebugText(const std::string& text);
            void CacheText(const std::string& text);
            std::string DebugCachedText();
            
            inline void DisplayText(const char* text) 
            {
                _lcd.display_text(10, 10, text);
            }
            inline void DisplayText(const std::string& text)
            {
                DisplayText(text.c_str());
            }
            inline void ButtonPress()
            {
                ev3fast::Button::ButtonPress();
            }
            inline void ButtonPressDisplayText(const std::string& text)
            {
                DisplayText(text);
                ev3fast::Button::ButtonPress();
            }

            static void EnsureDir(const std::string& dir_name);
            static void EnsureDir(const char* dir_name);

        protected:
            std::string _log_dir_path;

        private:
            std::string _log_file_path; 
            
            std::string _cache;

            static constexpr const char* LOG_DIR = "./log";
            static constexpr const char* LOG_FILE_NAME = "/log.txt";
            static constexpr const int MAX_CACHE_SIZE = 4000;
            
            // ensures that the ./log directory exits.
            // DO NOT get this confused with the string get_log_dir_path returns!
            // get_log_dir_path returns the path to the log directory of the CURRENT run (these log directories are stored in ./log)
            void ensure_log_dir();

            static bool directory_exists(const char* path);
            static bool directory_exists(const std::string& path);
            std::string get_log_dir_path() const;
            void open_file();

            mutable std::ofstream out_file;

            ev3fast::Lcd _lcd;

    };
}


#endif // DEBUGGER_H
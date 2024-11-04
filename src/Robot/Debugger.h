namespace Robot
{
    class Debugger
    {
        public:
            Debugger();
            Debugger(const string& log_dir_path, const string &file_name);
            virtual ~Debugger();
            void DebugText(const string& text);
            void CacheText(const string& text);
            string DebugCachedText();
            
            inline void DisplayText(const char* text) 
            {
                _lcd.display_text(10, 10, text);
            }
            inline void DisplayText(const string& text)
            {
                DisplayText(text.c_str());
            }
            inline void ButtonPressDisplayText(const string& text)
            {
                DisplayText(text);
                Button::ButtonPress();
            }

            static void EnsureDir(const string& dir_name);
            static void EnsureDir(const char* dir_name);

        protected:
            string _log_dir_path;

        private:
            string _log_file_path; 
            
            string _cache;

            static constexpr const char* LOG_DIR = "./log";
            static constexpr const char* LOG_FILE_NAME = "/log.txt";
            static constexpr const int MAX_CACHE_SIZE = 4000;
            
            // ensures that the ./log directory exits.
            // DO NOT get this confused with the string get_log_dir_path returns!
            // get_log_dir_path returns the path to the log directory of the CURRENT run (these log directories are stored in ./log)
            void ensure_log_dir();

            static bool directory_exists(const char* path);
            static bool directory_exists(const string& path);
            string get_log_dir_path() const;
            void open_file();

            mutable ofstream out_file;

            Lcd _lcd;

    };
}
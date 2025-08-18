#ifndef MOTOR_H
#define MOTOR_H

#include <string>
#include <functional>
#include <poll.h>
#include <map>
#include <set>
#include <cmath>
#include "EV3Fast/Device.h"  
#include "EV3Fast/Cache.h"  
#include "EV3Fast/Funcs.h"

namespace ev3fast
{
    class Motor : public Device
    {

        private:
            int _fd_command;
            int _fd_duty_cycle;
            int _fd_duty_cycle_sp;
            int _fd_polarity;
            int _fd_position;
            int _fd_position_sp;
            int _fd_ramp_down_sp;
            int _fd_ramp_up_sp;
            int _fd_speed;
            int _fd_speed_sp;
            int _fd_state;
            int _fd_stop_action;
            int _fd_time_sp;

            size_t _position_length;
            const char* _position_addr;

            double _max_rps;
            double _max_rpm;
            double _max_dps;
            double _max_dpm;

            // pre_reads
            std::string _commands;
            int _count_per_rot;
            int _count_per_m;
            int _full_travel_count;        
            int _max_speed;
            std::string _stop_actions;

            int _position_sum_angle = 0;
        protected:
            void pre_read() override;
            
        public:
        
            constexpr static int _LEFT_MOTOR_SIGN =  1;
            constexpr static int _RIGHT_MOTOR_SIGN = -1;

            static constexpr double _ANGLE_TO_CM = 360/17.85; // 360 / 17.85   360 / 17.6 helyett
            static constexpr int _DEGREE_TO_CM = 6;
            
            static constexpr char COMMAND_RESET[] = "reset";
            static constexpr char COMMAND_RUN_DIRECT[] = "run-direct";
            static constexpr char COMMAND_RUN_FOREVER[] = "run-forever";
            static constexpr char COMMAND_RUN_TIMED[] = "run-timed";
            static constexpr char COMMAND_RUN_TO_ABS_POS[] = "run-to-abs-pos";
            static constexpr char COMMAND_RUN_TO_REL_POS[] = "run-to-rel-pos";
            static constexpr char COMMAND_STOP[] = "stop";
            
            static constexpr char ENCODER_POLARITY_INVERSED[] = "inversed";
            static constexpr char ENCODER_POLARITY_NORMAL[] = "normal";
            static constexpr char POLARITY_INVERSED[] = "inversed";
            static constexpr char POLARITY_NORMAL[] = "normal";
            
            static constexpr char STATE_HOLDING[] = "holding";
            static constexpr char STATE_OVERLOADED[] = "overloaded";
            static constexpr char STATE_RAMPING[] = "ramping";
            static constexpr char STATE_RUNNING[] = "running";
            static constexpr char STATE_STALLED[] = "stalled";
            
            static constexpr char STOP_ACTION_BRAKE[] = "brake";
            static constexpr char STOP_ACTION_COAST[] = "coast";
            static constexpr char STOP_ACTION_HOLD[] = "hold";

            Motor(const std::string& port, const std::string& driver_name);
            ~Motor() override;

            inline Motor& set_command(const char *command)
            {        
                write_c_string(_fd_command, command);
                return *this;
            }

            inline int get_duty_cycle() const
            {
                return fast_atoi(read_c_string(_fd_duty_cycle, 4));
            }
            
            inline int get_duty_cycle_sp() const
            {
                return fast_atoi(read_c_string(_fd_duty_cycle_sp, 4));
            }
            inline Motor& set_duty_cycle_sp(const int value)
            {
                write_c_string(_fd_duty_cycle_sp, Cache::get_cached_char(value));
                return *this;
            }

            inline bool is_holding() const
            {
                return get_state().find(STATE_HOLDING) != std::string::npos;
            }
            inline bool is_overloaded() const
            {
                return get_state().find(STATE_OVERLOADED) != std::string::npos;
            }
            inline bool is_ramping() const
            {
                return get_state().find(STATE_RAMPING) != std::string::npos;
            }
            inline bool is_running() const
            {
                return get_state().find(STATE_RUNNING) != std::string::npos;
            }
            inline bool is_stalled() const
            {
                return get_state().find(STATE_STALLED) != std::string::npos;
            }

            inline std::string get_state() const
            {
                return readString(_fd_state, 20);
            }

            inline std::string get_polarity() const
            {
                return readString(_fd_polarity, 15);
            }
            inline Motor& set_polarity(const char *value)
            {
                write_c_string(_fd_polarity, value);
                return *this;
            } 

            inline int get_position_angle() const {return fast_atoi(read_c_string(_fd_position, 8));}
            inline Motor& set_position_angle(const int value)
            {
                _position_sum_angle += get_position_angle() - value;
                write_c_string(_fd_position, Cache::get_cached_char(value));
                return *this;
            }
            inline int get_position_sum_angle() const
            {
                return _position_sum_angle;
            }
            inline Motor& reset_position()
            {
                _position_sum_angle += get_position_angle();
                write_c_string(_fd_position, "0");
            }
            
            inline Motor& set_position_cm(const double value)
            {
                return set_position_angle(static_cast<int>(value * _ANGLE_TO_CM));
            }
            inline double get_position_cm() const
            {
                return static_cast<double>(get_position_angle()) / _ANGLE_TO_CM;
            }
            inline double get_position_sum_cm() const
            {
                return static_cast<double>(_position_sum_angle) / _ANGLE_TO_CM;
            }
            inline int get_position_sp() const{return fast_atoi(read_c_string(_fd_position_sp, 8));}
            inline Motor& set_position_sp(const int value)
            {
                write_c_string(_fd_position_sp, Cache::get_cached_char(value));
                return *this;
            }

            inline int get_ramp_down_sp() const
            {
                return fast_atoi(read_c_string(_fd_ramp_down_sp, 5));
            }
            inline Motor& set_ramp_down_sp(const int value)
            {
                write_c_string(_fd_ramp_down_sp, Cache::get_cached_char(value));
                return *this;
            }

            inline int get_ramp_up_sp() const
            {
                return fast_atoi(read_c_string(_fd_ramp_up_sp, 5));
            }
            inline Motor& set_ramp_up_sp(const int value)
            {
                write_c_string(_fd_ramp_up_sp, Cache::get_cached_char(value));
                return *this;
            } 

            inline int get_speed() const
            {
                return fast_atoi(read_c_string(_fd_speed, 6));
            }

            inline int get_speed_sp() const 
            {
                return fast_atoi(read_c_string(_fd_speed_sp, 6));
            }
            inline Motor& set_speed_sp(const int value)
            {
                write_c_string(_fd_speed_sp, Cache::get_cached_char(value));
                return *this;
            }

            inline std::string get_stop_action() const
            {
                return readString(_fd_stop_action, 10);
            }
            inline Motor& set_stop_action(const char *value)
            {
                write_c_string(_fd_stop_action, value);
                return *this;
            }

            inline int get_time_sp() const
            {
                return fast_atoi(read_c_string(_fd_position_sp, 5));
            }
            inline Motor& set_time_sp(const int value)
            {
                write_c_string(_fd_time_sp, Cache::get_cached_char(value));
                return *this;
            }
            inline int get_angles_left(const int distance_angle) const
            {
                return std::abs(distance_angle) - std::abs(get_position_angle());
            }
            inline double get_cm_left(const double distance_cm) const
            {
                return std::abs(distance_cm) - std::abs(get_position_cm());
            }
            inline bool is_moving() const
            {
                return get_speed() != 0;
            }
            inline Motor& reset()
            {
                set_command(COMMAND_RESET);
                return *this;
            }
            inline Motor& run_direct()
            {
                set_command(COMMAND_RUN_DIRECT);
                return *this;
            }
            inline Motor& run_forever()
            {
                set_command(COMMAND_RUN_FOREVER);
                return *this;
            }
            inline Motor& run_forever(const int speed_sp)
            {
                set_speed_sp(speed_sp);
                set_command(COMMAND_RUN_FOREVER);
                return *this;
            }
            inline Motor& run_timed()
            {
                set_command(COMMAND_RUN_TIMED);
                return *this;
            }
            inline Motor& run_to_abs_pos()
            {
                set_command(COMMAND_RUN_TO_ABS_POS);
                return *this;
            }
            inline Motor& run_to_rel_pos()
            {
                set_command(COMMAND_RUN_TO_REL_POS);
                return *this;
            }

            Motor& run_timed(const int time_sp, const int speed_sp, const char* stop_action = STOP_ACTION_BRAKE);
            Motor& run_to_abs_pos(const int position_sp,const int speed_sp, const char* stop_action = STOP_ACTION_BRAKE);
            Motor& run_to_rel_pos( const int position_sp, const int speed_sp, const char* stop_action = STOP_ACTION_BRAKE);
            bool wait(std::function<bool(const std::string&)> cond, int timeout = -1);
            bool wait_until_not_moving(int timeout = -1);
            bool wait_until_not_moving2(int timeout = -1);
            inline void wait_until_abs_position_angle(const int position) const {while(true) if(std::abs(get_position_angle()) > position) break;}
            

            inline Motor& stop(const char *stop_action)
            {
                set_stop_action(stop_action);
                set_command(COMMAND_STOP);
                return *this;
            }
            inline Motor& stop()
            {
                set_command(COMMAND_STOP);
                return *this;
            }

            
    };
}

#endif // MOTOR_H

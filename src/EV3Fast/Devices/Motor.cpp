#include "Motor.h"
#include <unistd.h>
#include <iostream>
#include <fcntl.h>
#include <cstring>

namespace ev3fast
{
    constexpr char Motor::COMMAND_RESET[];
    constexpr char Motor::COMMAND_RUN_DIRECT[];
    constexpr char Motor::COMMAND_RUN_FOREVER[];
    constexpr char Motor::COMMAND_RUN_TIMED[];
    constexpr char Motor::COMMAND_RUN_TO_ABS_POS[];
    constexpr char Motor::COMMAND_RUN_TO_REL_POS[];
    constexpr char Motor::COMMAND_STOP[];

    constexpr char Motor::ENCODER_POLARITY_INVERSED[];
    constexpr char Motor::ENCODER_POLARITY_NORMAL[];
    constexpr char Motor::POLARITY_INVERSED[];
    constexpr char Motor::POLARITY_NORMAL[];

    constexpr char Motor::STATE_HOLDING[];
    constexpr char Motor::STATE_OVERLOADED[];
    constexpr char Motor::STATE_RAMPING[];
    constexpr char Motor::STATE_RUNNING[];
    constexpr char Motor::STATE_STALLED[];

    constexpr char Motor::STOP_ACTION_BRAKE[];
    constexpr char Motor::STOP_ACTION_COAST[];
    constexpr char Motor::STOP_ACTION_HOLD[];

    constexpr double Motor::_ANGLE_TO_CM;

    
    Motor::Motor(const std::string& port, const std::string& driver_name) : Device(port, "/sys/class/tacho-motor/motor", driver_name)
    {
        _max_speed = 1200;
        _count_per_rot = 360;
        _max_rps = static_cast<double>(_max_speed) / static_cast<double>(_count_per_rot);
        _max_rpm = _max_rps * 60;
        _max_dps = _max_rps * 360;
        _max_dpm = _max_rpm * 360;

        _fd_command = open_fd("command", O_WRONLY);
        _fd_duty_cycle = open_fd("duty_cycle", O_RDONLY);
        _fd_duty_cycle_sp = open_fd("duty_cycle_sp", O_RDWR);
        _fd_polarity = open_fd("polarity", O_RDWR);
        _fd_position = open_fd("position", O_RDWR);
        _fd_position_sp = open_fd("position_sp", O_RDWR);
        _fd_ramp_down_sp = open_fd("ramp_down_sp", O_RDWR);
        _fd_ramp_up_sp = open_fd("ramp_up_sp", O_RDWR);
        _fd_speed = open_fd("speed", O_RDONLY);
        _fd_speed_sp = open_fd("speed_sp", O_RDWR);
        _fd_state = open_fd("state", O_RDONLY);
        _fd_stop_action = open_fd("stop_action", O_RDWR);
        _fd_time_sp = open_fd("time_sp", O_RDWR);
    }
    Motor::~Motor()
    {
        close(_fd_command);
        close(_fd_duty_cycle);
        close(_fd_duty_cycle_sp);
        close(_fd_polarity);
        close(_fd_position_sp);
        close(_fd_ramp_down_sp);
        close(_fd_ramp_up_sp);
        close(_fd_speed);
        close(_fd_speed_sp);
        close(_fd_state);
        close(_fd_stop_action);
        close(_fd_time_sp);
    }
    void Motor::pre_read()
    {
        Device::pre_read();
        _commands = get_pre_read_string("commands");
        _count_per_rot = get_pre_read_int("count_per_rot");
        _count_per_m = get_pre_read_int("count_per_m");
        _full_travel_count = get_pre_read_int("full_travel_count");
        _max_speed = get_pre_read_int("max_speed");
        _stop_actions = get_pre_read_string("stop_actions");
    }
    Motor &Motor::run_timed(const int time_sp, const int speed_sp, const char *stop_action)
    {
        set_speed_sp(speed_sp);
        set_time_sp(time_sp);
        set_stop_action(stop_action);
        set_command(COMMAND_RUN_TIMED);
        return *this;
    }
    Motor &Motor::run_to_abs_pos(const int position_sp, const int speed_sp, const char *stop_action)
    {
        set_speed_sp(speed_sp);
        set_position_sp(position_sp);
        set_stop_action(stop_action);
        set_command(COMMAND_RUN_TO_ABS_POS);
        return *this;
    }
    Motor &Motor::run_to_rel_pos(const int position_sp, const int speed_sp, const char *stop_action)
    {
       set_speed_sp(speed_sp);
       set_position_sp(position_sp);
       set_stop_action(stop_action);
       set_command(COMMAND_RUN_TO_REL_POS);
       return *this;
    }
    bool Motor::wait(std::function<bool(const std::string &)> cond, int timeout)
    {
        struct pollfd pfd;
        pfd.fd = _fd_state;
        pfd.events = POLLIN;

        while (true) {
            int ret = poll(&pfd, 1, timeout);

            if (ret == 0) {
                // Timeout reached
                return false;
            } else if (ret < 0) {
                // Error occurred
                perror("poll");
                return false;
            }

            if (pfd.revents & POLLIN) {
                if (cond(get_state())) {
                    return true;
                }
            }
        }
    }

    bool Motor::wait_until_not_moving(int timeout)
    {
        return this->wait([this](const std::string& state) {
            return state.find(STATE_RUNNING) == std::string::npos || state.find(STATE_STALLED) != std::string::npos;
        }, timeout);
    }

    bool Motor::wait_until_not_moving2(int timeout)
    {
        struct pollfd pfd;
        pfd.fd = _fd_speed;
        pfd.events = POLLIN;

        while (true) {
            int ret = poll(&pfd, 1, timeout);

            if (ret == 0) {
                // Timeout reached
                return false;
            } else if (ret < 0) {
                // Error occurred
                perror("poll");
                return false;
            }

            if (pfd.revents & POLLIN) {
                if (get_speed() == 0) {
                    return true;
                }
            }
        }
    }
}
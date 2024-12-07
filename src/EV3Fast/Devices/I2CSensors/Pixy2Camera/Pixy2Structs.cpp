#include "Pixy2Structs.h"


namespace ev3fast
{
   Pixy2Structs::Pixy2Structs()
        : _header_response(),
          _get_version_request(),
          _get_version_response(),
          _get_resolution_request(),
          _get_resolution_response(),
          _set_brightness_request(128), 
          _set_brightness_response(),
          _set_servos_request(100, 100), 
          _set_servos_response(),
          _set_led_request(255, 0, 0), 
          _set_led_response(),
          _set_lamp_request(1, 1), 
          _set_lamp_response(),
          _get_fps_request(),
          _get_fps_response(),
          _get_blocks_request(1, 10), 
          _get_blocks_response(),
          _set_mode_request(3), 
          _set_mode_response(),
          _set_next_turn_request(90), 
          _set_next_turn_response(),
          _set_default_turn_request(45),
          _set_default_turn_response(),
          _set_vector_request(1), 
          _set_vector_response(),
          _reverse_vector_request(),
          _reverse_vector_response(),
          _get_rgb_request(100, 200, 1),
          _get_rgb_response()
    {
    }
}
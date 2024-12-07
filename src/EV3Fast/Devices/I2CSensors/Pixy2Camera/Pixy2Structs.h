#ifndef PIXY2STRUCTS_H
#define PIXY2STRUCTS_H

#include <cstdint>
#include <cstring>

namespace ev3fast
{

    struct HeaderResponse
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
    };
    
    struct GetVersionRequest 
    {
        uint16_t sync = 0xc1ae;          
        uint8_t packetType = 14;     
        uint8_t payloadLength = 0;  

        GetVersionRequest() = default;
    };

    struct GetVersionResponse 
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint16_t hardwareVersion;
        uint8_t firmwareMajor;
        uint8_t firmwareMinor;
        uint16_t firmwareBuild;
        char firmwareType[9];
    };   
    struct GetResolutionRequest 
    {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 12;
        uint8_t payloadLength = 1;
        uint8_t type = 0;

        GetResolutionRequest() = default;
    };

    struct GetResolutionResponse 
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint16_t frameWidth;
        uint16_t frameHeight;
    };

    struct SetBrightnessRequest {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 16;
        uint8_t payloadLength = 1;
        uint8_t brightness;

        SetBrightnessRequest(uint8_t brightnessValue)
            : brightness(brightnessValue) {}
    };

    struct SetBrightnessResponse {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result;
    };

    struct SetServosRequest {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 18;
        uint8_t payloadLength = 4;
        uint16_t s0 = 0; 
        uint16_t s1 = 0; 

        SetServosRequest(uint16_t s0Value = 0, uint16_t s1Value = 0)
            : s0(s0Value), s1(s1Value) {}
    };

    struct SetServosResponse {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result;
    };

    struct SetLEDRequest {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 20;
        uint8_t payloadLength = 3;
        uint8_t r = 0;
        uint8_t g = 0; 
        uint8_t b = 0;

        SetLEDRequest(uint8_t rValue = 0, uint8_t gValue = 0, uint8_t bValue = 0)
            : r(rValue), g(gValue), b(bValue) {}
    };

    struct SetLEDResponse {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result;
    };

    struct SetLampRequest {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 22;
        uint8_t payloadLength = 2;
        uint8_t upper = 0;
        uint8_t lower = 0;

        SetLampRequest(uint8_t upperValue = 0, uint8_t lowerValue = 0)
            : upper(upperValue), lower(lowerValue) {}
    };

    struct SetLampResponse 
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result;
    };

    struct GetFPSRequest {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 24;
        uint8_t payloadLength = 0;

        GetFPSRequest() = default;
    };

    struct GetFPSResponse {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint8_t fps;
    };

    struct GetBlocksRequest 
    {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 32;
        uint8_t payloadLength = 2;
        uint8_t sigmap = 0;
        uint8_t maxBlocks = 0;

        GetBlocksRequest(uint8_t sigmapValue = 1, uint8_t maxBlocksValue = 1)
            : sigmap(sigmapValue), maxBlocks(maxBlocksValue) {}
    };

    struct GetBlocksResponse 
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint16_t signature;
        uint16_t xCenter;
        uint16_t yCenter;
        uint16_t width;
        uint16_t height;
        uint16_t angle;
        uint8_t trackingIndex;
        uint8_t age;
    };

    struct SetModeRequest 
    {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 54;
        uint8_t payloadLength = 1;
        uint8_t mode = 0;

        SetModeRequest(uint8_t modeValue = 0)
            : mode(modeValue) {}
    };

    struct SetModeResponse 
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result;
    };

    struct SetNextTurnRequest 
    {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 58;
        uint8_t payloadLength = 2;
        uint16_t angle;

        SetNextTurnRequest(uint16_t angleValue)
            : angle(angleValue) {}
    };

    struct SetNextTurnResponse 
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result; 
    };

    struct SetDefaultTurnRequest 
    {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 60;
        uint8_t payloadLength = 2;
        uint16_t angle;

        SetDefaultTurnRequest(uint16_t angleValue)
            : angle(angleValue) {}
    };

    struct SetDefaultTurnResponse 
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result;  
    };

    struct SetVectorRequest 
    {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 56;
        uint8_t payloadLength = 1;
        uint8_t vectorIndex; 

        SetVectorRequest(uint8_t vectorIndexValue)
            : vectorIndex(vectorIndexValue) {}
    };

    struct SetVectorResponse
     {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result;  
    };

    struct ReverseVectorRequest 
    {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 62;
        uint8_t payloadLength = 0; 
        ReverseVectorRequest() = default;
    };

    struct ReverseVectorResponse 
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result;
    };

    struct GetRGBRequest 
    {
        uint16_t sync = 0xc1ae;
        uint8_t packetType = 112;
        uint8_t payloadLength = 5;
        uint16_t x = 0;      
        uint16_t y = 0;      
        uint8_t saturate = 0;

        GetRGBRequest(uint16_t xValue = 0, uint16_t yValue = 0, uint8_t saturateValue = 0)
            : x(xValue), y(yValue), saturate(saturateValue) {}
    };

    struct GetRGBResponse 
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint8_t blue;
        uint8_t green;
        uint8_t red;
    };

    class Pixy2Structs
    {
        public:
            Pixy2Structs();
        protected:
            HeaderResponse _header_response;
            GetVersionRequest _get_version_request;
            GetVersionResponse _get_version_response;
            GetResolutionRequest _get_resolution_request;
            GetResolutionResponse _get_resolution_response;
            SetBrightnessRequest _set_brightness_request;
            SetBrightnessResponse _set_brightness_response;
            SetServosRequest _set_servos_request;
            SetServosResponse _set_servos_response;
            SetLEDRequest _set_led_request;
            SetLEDResponse _set_led_response;
            SetLampRequest _set_lamp_request;
            SetLampResponse _set_lamp_response;
            GetFPSRequest _get_fps_request;
            GetFPSResponse _get_fps_response;
            GetBlocksRequest _get_blocks_request;
            GetBlocksResponse _get_blocks_response;
            SetModeRequest _set_mode_request;
            SetModeResponse _set_mode_response;
            SetNextTurnRequest _set_next_turn_request;
            SetNextTurnResponse _set_next_turn_response;
            SetDefaultTurnRequest _set_default_turn_request;
            SetDefaultTurnResponse _set_default_turn_response;
            SetVectorRequest _set_vector_request;
            SetVectorResponse _set_vector_response;
            ReverseVectorRequest _reverse_vector_request;
            ReverseVectorResponse _reverse_vector_response;
            GetRGBRequest _get_rgb_request;
            GetRGBResponse _get_rgb_response;
    };
    
}

#endif // PIXY2STRUCTS_H

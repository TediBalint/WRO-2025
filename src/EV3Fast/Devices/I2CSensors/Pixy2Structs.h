#ifndef PIXY2STRUCTS_H
#define PIXY2STRUCTS_H

#include <cstdint>
#include <cstring>

namespace ev3fast
{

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
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint8_t type;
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
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint8_t brightness;
    };

    struct SetBrightnessResponse {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result;
    };

    struct SetServosRequest {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t s0; 
        uint16_t s1; 
    };

    struct SetServosResponse {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result;
    };

    struct SetLEDRequest {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint8_t r;
        uint8_t g; 
        uint8_t b; 
    };

    struct SetLEDResponse {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result;
    };

    struct SetLampRequest {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint8_t upper;
        uint8_t lower;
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
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
    };

    struct GetFPSResponse {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t fps;
    };

    struct GetBlocksRequest 
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint8_t sigmap;
        uint8_t maxBlocks;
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
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint8_t mode;
    };

    struct SetModeResponse 
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t checksum;
        uint32_t result;
    };

    struct GetRGBRequest 
    {
        uint16_t sync;
        uint8_t packetType;
        uint8_t payloadLength;
        uint16_t x;      
        uint16_t y;      
        uint8_t saturate; 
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
}

#endif // PIXY2STRUCTS_H
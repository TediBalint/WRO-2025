namespace Robot
{
    class Sensors
    {
        public:
            ColorSensor leftColorSensor;
            ColorSensor rightColorSensor;
            GyroSensor gyroSensor;
            Sensors(const string& left_color_sensor_port, const string& right_color_sensor_port, const string& gyro_sensor_port);
    };
}
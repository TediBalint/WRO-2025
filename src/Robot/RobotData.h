namespace Robot
{
    class RobotData
    {
        public:
            RobotData(const int angle, const int left_motor_angle, const int right_motor_angle);
            RobotData(Robot& robot);
            void SetData(Robot& robot);

            inline int GetAngle() const {return _angle;}
            inline int GetLeftMotorPositionAngle() const {return _left_position;}
            inline int GetRightMotorPoisitonAngle() const {return _right_position;}

            void Print();
            void Print(const string& s);
            void Debug(Robot& debugger);
            void Debug(Robot& debugger, const string& s);

            string GetDefaultString() const;

        private:
            int _angle;
            int _left_position;
            int _right_position;

    };
}
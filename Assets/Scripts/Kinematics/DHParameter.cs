using AA1.Core;

namespace AA1.Kinematics
{

    public struct DHParameter
    {

        public string Name;

        public float A;

        public float AlphaDeg;

        public float D;

        public float ThetaOffsetDeg;

        public float MinDeg;

        public float MaxDeg;

        public float MaxSpeedDeg;

        public float MaxAccelDeg;

        public float RangeDeg
        {
            get { return MaxDeg - MinDeg; }
        }

        public DHParameter(string name, float a, float alphaDeg, float d, float thetaOffsetDeg,
                           float minDeg, float maxDeg, float maxSpeedDeg, float maxAccelDeg)
        {
            Name = name;
            A = a;
            AlphaDeg = alphaDeg;
            D = d;
            ThetaOffsetDeg = thetaOffsetDeg;
            MinDeg = minDeg;
            MaxDeg = maxDeg;
            MaxSpeedDeg = maxSpeedDeg;
            MaxAccelDeg = maxAccelDeg;
        }

        public Mat4 ToMatrix(float commandedDegrees)
        {
            float theta = (commandedDegrees + ThetaOffsetDeg) * MathUtil.Deg2Rad;
            float alpha = AlphaDeg * MathUtil.Deg2Rad;

            return Mat4.RotZ(theta) * Mat4.Translate(A, 0f, D) * Mat4.RotX(alpha);
        }

        public float LinkSpan
        {
            get { return (float)System.Math.Sqrt(A * A + D * D); }
        }

        public float ClampAngle(float degrees)
        {
            return MathUtil.Clamp(degrees, MinDeg, MaxDeg);
        }

        public bool IsInsideLimits(float degrees, float toleranceDeg)
        {
            return degrees >= MinDeg - toleranceDeg && degrees <= MaxDeg + toleranceDeg;
        }
    }
}

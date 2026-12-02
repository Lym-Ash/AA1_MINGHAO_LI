using AA1.Core;

namespace AA1.Kinematics
{

    public static class RobotDefinition
    {
        public const float BaseHeight = 0.30f;
        public const float UpperArm = 0.42f;
        public const float Forearm = 0.34f;
        public const float WristLength = 0.12f;

        public const float LinkRadius = 0.045f;

        public const float PlanningMargin = 0.035f;

        public static DHParameter[] CreateJoints()
        {
            return new DHParameter[]
            {
                new DHParameter("Base",        0f,            90f, BaseHeight,   0f, -170f, 170f,  60f, 120f),
                new DHParameter("Hombro",      UpperArm,       0f, 0f,          0f,  -60f, 120f,  45f,  90f),
                new DHParameter("Codo",        Forearm,        0f, 0f,          0f, -140f, 140f,  60f, 120f),
                new DHParameter("MuñecaPitch", 0f,            90f, 0f,          0f, -120f, 120f,  90f, 180f),
                new DHParameter("MuñecaGiro",  0f,             0f, WristLength, 0f, -180f, 180f, 120f, 240f),
            };
        }

        public static Mat4 CreateToolOffset()
        {
            return Mat4.Translate(0f, 0f, 0.06f);
        }

        public static float[] HomePose()
        {
            return new float[] { 0f, 55f, 65f, 20f, 0f };
        }

        public static float[] StandbyPose()
        {
            return new float[] { 0f, 75f, 35f, 15f, 0f };
        }

        public static DHChain CreateChain()
        {
            DHChain chain = new DHChain(CreateJoints());
            chain.ToolOffset = CreateToolOffset();
            return chain;
        }
    }
}

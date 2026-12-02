using AA1.Core;
using AA1.Kinematics;

namespace AA1.Motion
{

    public class JointLimiter
    {
        private readonly DHParameter[] _limits;

        public float[] Angles;
        public float[] Velocities;
        public float[] Targets;

        public float Gain = 8f;

        public float SettleToleranceDeg = 0.1f;

        public JointLimiter(DHParameter[] limits)
        {
            _limits = limits;
            int n = limits.Length;
            Angles = new float[n];
            Velocities = new float[n];
            Targets = new float[n];
        }

        public int JointCount
        {
            get { return _limits.Length; }
        }

        public DHParameter Limit(int index)
        {
            return _limits[index];
        }

        public void SetTargets(float[] targets)
        {
            for (int i = 0; i < _limits.Length; i++)
            {
                Targets[i] = _limits[i].ClampAngle(targets[i]);
            }
        }

        public void SetTarget(int index, float degrees)
        {
            Targets[index] = _limits[index].ClampAngle(degrees);
        }

        public void AddDelta(int index, float deltaDegrees)
        {
            SetTarget(index, Targets[index] + deltaDegrees);
        }

        public void SnapTo(float[] angles)
        {
            for (int i = 0; i < _limits.Length; i++)
            {
                Angles[i] = _limits[i].ClampAngle(angles[i]);
                Targets[i] = Angles[i];
                Velocities[i] = 0f;
            }
        }

        public void RestoreAngles(float[] angles)
        {
            for (int i = 0; i < _limits.Length; i++)
            {
                Angles[i] = _limits[i].ClampAngle(angles[i]);
                Velocities[i] = 0f;
            }
        }

        public void Step(float deltaTime)
        {
            if (deltaTime <= 0f) return;

            for (int i = 0; i < _limits.Length; i++)
            {
                DHParameter j = _limits[i];
                float error = Targets[i] - Angles[i];

                float desiredVelocity = error * Gain;
                if (desiredVelocity > j.MaxSpeedDeg) desiredVelocity = j.MaxSpeedDeg;
                if (desiredVelocity < -j.MaxSpeedDeg) desiredVelocity = -j.MaxSpeedDeg;

                float maxDeltaV = j.MaxAccelDeg * deltaTime;
                Velocities[i] = MathUtil.MoveTowards(Velocities[i], desiredVelocity, maxDeltaV);

                Angles[i] += Velocities[i] * deltaTime;

                if (Angles[i] > j.MaxDeg)
                {
                    Angles[i] = j.MaxDeg;
                    if (Velocities[i] > 0f) Velocities[i] = 0f;
                }
                else if (Angles[i] < j.MinDeg)
                {
                    Angles[i] = j.MinDeg;
                    if (Velocities[i] < 0f) Velocities[i] = 0f;
                }

                if (System.Math.Abs(error) < SettleToleranceDeg && System.Math.Abs(Velocities[i]) < SetToleranceVelocity(j))
                {
                    Angles[i] = Targets[i];
                    Velocities[i] = 0f;
                }
            }
        }

        private static float SetToleranceVelocity(DHParameter j)
        {
            return j.MaxSpeedDeg * 0.02f;
        }

        public bool IsSettled()
        {
            for (int i = 0; i < _limits.Length; i++)
            {
                if (System.Math.Abs(Targets[i] - Angles[i]) > SettleToleranceDeg) return false;
                if (System.Math.Abs(Velocities[i]) > SetToleranceVelocity(_limits[i])) return false;
            }
            return true;
        }

        public float NormalizedSpeed()
        {
            float max = 0f;
            for (int i = 0; i < _limits.Length; i++)
            {
                float ratio = System.Math.Abs(Velocities[i]) / _limits[i].MaxSpeedDeg;
                if (ratio > max) max = ratio;
            }
            return max;
        }

        public float[] CopyAngles()
        {
            float[] copy = new float[_limits.Length];
            System.Array.Copy(Angles, copy, _limits.Length);
            return copy;
        }

        public float[] CopyTargets()
        {
            float[] copy = new float[_limits.Length];
            System.Array.Copy(Targets, copy, _limits.Length);
            return copy;
        }
    }
}

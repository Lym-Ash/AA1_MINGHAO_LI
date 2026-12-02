using UnityEngine;

namespace AA1.Core
{

    public static class MathUtil
    {
        public const float Deg2Rad = Mathf.PI / 180f;
        public const float Rad2Deg = 180f / Mathf.PI;

        public static float Clamp(float v, float min, float max)
        {
            return v < min ? min : (v > max ? max : v);
        }

        public static float Clamp01(float v)
        {
            return v < 0f ? 0f : (v > 1f ? 1f : v);
        }

        public static float Lerp(float a, float b, float t)
        {
            return a + (b - a) * Clamp01(t);
        }

        public static float LerpUnclamped(float a, float b, float t)
        {
            return a + (b - a) * t;
        }

        public static float WrapDegrees(float degrees)
        {
            float d = degrees % 360f;
            if (d > 180f) d -= 360f;
            if (d <= -180f) d += 360f;
            return d;
        }

        public static float DeltaAngle(float fromDeg, float toDeg)
        {
            return WrapDegrees(toDeg - fromDeg);
        }

        public static float MoveTowards(float current, float target, float maxDelta)
        {
            float diff = target - current;
            if (Mathf.Abs(diff) <= maxDelta) return target;
            return current + Mathf.Sign(diff) * maxDelta;
        }

        public static float SmoothStep(float t)
        {
            t = Clamp01(t);
            return t * t * (3f - 2f * t);
        }

        public static float SmootherStep(float t)
        {
            t = Clamp01(t);
            return t * t * t * (t * (t * 6f - 15f) + 10f);
        }

        public static float EaseInOutCosine(float t)
        {
            t = Clamp01(t);
            return (1f - Mathf.Cos(t * Mathf.PI)) * 0.5f;
        }

        public static float EaseOutCubic(float t)
        {
            t = Clamp01(t) - 1f;
            return t * t * t + 1f;
        }

        public static float EaseInCubic(float t)
        {
            t = Clamp01(t);
            return t * t * t;
        }

        public static bool Approximately(float a, float b, float tolerance)
        {
            return Mathf.Abs(a - b) <= tolerance;
        }
    }
}

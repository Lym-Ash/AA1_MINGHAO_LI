using System.Collections.Generic;
using AA1.Core;
using AA1.Kinematics;
using UnityEngine;

namespace AA1.Motion
{

    public class TimedJointPath
    {

        private const float PeakSpeedFactor = 1.875f;
        private const float PeakAccelFactor = 5.7735f;

        private float[][] _nodes;
        private float[] _segmentDurations;
        private float[] _cumulative;
        private float _duration;
        private float _time;
        private int _jointCount;

        public int NodeCount
        {
            get { return _nodes != null ? _nodes.Length : 0; }
        }

        public float Duration
        {
            get { return _duration; }
        }

        public float Progress01
        {
            get { return _duration <= 0f ? 1f : MathUtil.Clamp01(_time / _duration); }
        }

        public bool IsFinished
        {
            get { return _time >= _duration; }
        }

        public static TimedJointPath Create(List<float[]> nodes, DHChain chain, float speedScale)
        {
            if (nodes == null || nodes.Count == 0) return null;

            TimedJointPath path = new TimedJointPath();
            path._jointCount = nodes[0].Length;
            path._nodes = new float[nodes.Count][];
            for (int i = 0; i < nodes.Count; i++)
            {
                float[] node = new float[path._jointCount];
                System.Array.Copy(nodes[i], node, path._jointCount);
                chain.ClampToLimits(node);
                path._nodes[i] = node;
            }

            int segmentCount = Mathf.Max(1, nodes.Count - 1);
            path._segmentDurations = new float[segmentCount];
            path._cumulative = new float[segmentCount];

            float scale = Mathf.Max(0.05f, speedScale);
            float cumulative = 0f;

            for (int s = 0; s < segmentCount; s++)
            {
                float duration = 0f;
                for (int j = 0; j < path._jointCount; j++)
                {
                    DHParameter joint = chain.Joint(j);
                    float delta = Mathf.Abs(path._nodes[s + 1][j] - path._nodes[s][j]);
                    if (delta < 1e-4f) continue;

                    float speed = Mathf.Max(1f, joint.MaxSpeedDeg * scale);
                    float accel = Mathf.Max(1f, joint.MaxAccelDeg * scale);

                    float bySpeed = PeakSpeedFactor * delta / speed;
                    float byAccel = Mathf.Sqrt(PeakAccelFactor * delta / accel);
                    float t = Mathf.Max(bySpeed, byAccel);
                    if (t > duration) duration = t;
                }

                path._segmentDurations[s] = Mathf.Max(0.02f, duration);
                cumulative += path._segmentDurations[s];
                path._cumulative[s] = cumulative;
            }

            path._duration = Mathf.Max(0.02f, cumulative);
            path._time = 0f;
            return path;
        }

        public void Advance(float deltaTime)
        {
            _time += Mathf.Max(0f, deltaTime);
        }

        public void Cancel()
        {
            _time = _duration;
        }

        public void Sample(float[] result)
        {
            if (_nodes == null || result == null) return;

            if (_nodes.Length == 1)
            {
                System.Array.Copy(_nodes[0], result, Mathf.Min(_nodes[0].Length, result.Length));
                return;
            }

            int segment = 0;
            while (segment < _segmentDurations.Length - 1 && _time > _cumulative[segment])
            {
                segment++;
            }

            float start = segment == 0 ? 0f : _cumulative[segment - 1];
            float length = _segmentDurations[segment];
            float local = length <= 1e-6f ? 1f : MathUtil.Clamp01((_time - start) / length);

            float eased = MathUtil.SmootherStep(local);

            for (int j = 0; j < _jointCount; j++)
            {
                result[j] = MathUtil.LerpUnclamped(_nodes[segment][j], _nodes[segment + 1][j], eased);
            }
        }
    }
}

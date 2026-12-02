using System;
using AA1.Core;

namespace AA1.Kinematics
{

    public class DHChain
    {
        private readonly DHParameter[] _joints;

        public DHChain(DHParameter[] joints)
        {
            if (joints == null || joints.Length == 0)
            {
                throw new ArgumentException("La cadena necesita al menos una articulación.");
            }

            _joints = new DHParameter[joints.Length];
            Array.Copy(joints, _joints, joints.Length);
            ToolOffset = Mat4.Identity;
        }

        public int JointCount
        {
            get { return _joints.Length; }
        }

        public DHParameter[] Joints
        {
            get
            {
                DHParameter[] copy = new DHParameter[_joints.Length];
                Array.Copy(_joints, copy, _joints.Length);
                return copy;
            }
        }

        public DHParameter Joint(int index)
        {
            return _joints[index];
        }

        public Mat4 ToolOffset { get; set; }

        public void ComputeFrames(float[] commandedDegrees, Mat4[] frames)
        {
            if (commandedDegrees == null || commandedDegrees.Length != _joints.Length)
            {
                throw new ArgumentException("Se esperaban " + _joints.Length + " ángulos articulares.");
            }
            if (frames == null || frames.Length < _joints.Length + 1)
            {
                throw new ArgumentException("El array de salida debe tener al menos " + (_joints.Length + 1) + " huecos.");
            }

            frames[0] = Mat4.Identity;
            for (int i = 0; i < _joints.Length; i++)
            {
                frames[i + 1] = frames[i] * _joints[i].ToMatrix(commandedDegrees[i]);
            }
        }

        public Mat4 ComputeToolMatrix(float[] commandedDegrees)
        {
            Mat4[] frames = new Mat4[_joints.Length + 1];
            ComputeFrames(commandedDegrees, frames);
            return frames[_joints.Length] * ToolOffset;
        }

        public Pose3 ComputeToolPose(float[] commandedDegrees)
        {
            return Pose3.FromMatrix(ComputeToolMatrix(commandedDegrees));
        }

        public Pose3 ComputeBasePose()
        {
            return Pose3.Identity;
        }

        public Vec3[] ComputeJointPoints(float[] commandedDegrees)
        {
            Mat4[] frames = new Mat4[_joints.Length + 1];
            ComputeFrames(commandedDegrees, frames);

            Vec3[] points = new Vec3[_joints.Length + 2];
            for (int i = 0; i <= _joints.Length; i++)
            {
                points[i] = frames[i].T;
            }
            points[_joints.Length + 1] = (frames[_joints.Length] * ToolOffset).T;
            return points;
        }

        public float MaxReach
        {
            get
            {
                float sum = 0f;
                for (int i = 0; i < _joints.Length; i++)
                {
                    sum += _joints[i].LinkSpan;
                }
                sum += (float)Math.Sqrt(ToolOffset.T.x * ToolOffset.T.x + ToolOffset.T.y * ToolOffset.T.y + ToolOffset.T.z * ToolOffset.T.z);
                return sum;
            }
        }

        public void ClampToLimits(float[] commandedDegrees)
        {
            for (int i = 0; i < _joints.Length; i++)
            {
                commandedDegrees[i] = _joints[i].ClampAngle(commandedDegrees[i]);
            }
        }

        public bool AllInsideLimits(float[] commandedDegrees, float toleranceDeg)
        {
            if (commandedDegrees == null || commandedDegrees.Length != _joints.Length) return false;
            for (int i = 0; i < _joints.Length; i++)
            {
                if (!_joints[i].IsInsideLimits(commandedDegrees[i], toleranceDeg)) return false;
            }
            return true;
        }

        public float[] ZeroPose()
        {
            return new float[_joints.Length];
        }
    }
}

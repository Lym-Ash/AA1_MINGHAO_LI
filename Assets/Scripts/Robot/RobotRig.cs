using AA1.Core;
using AA1.Kinematics;
using UnityEngine;

namespace AA1.Robot
{

    public class RobotRig : MonoBehaviour
    {

        public Transform[] Rotators = new Transform[0];

        public Transform[] Frames = new Transform[0];

        public Transform Tool;

        public Transform FingerLeft;
        public Transform FingerRight;

        public Transform JawPivot;

        public Transform Root;

        public float FingerOpenOffset = 0.085f;

        public float FingerClosedOffset = 0.012f;

        private float _fingerClosed;

        public int JointCount
        {
            get { return Rotators != null ? Rotators.Length : 0; }
        }

        public void ApplyJointAngles(float[] commandedDegrees)
        {
            if (commandedDegrees == null) return;
            int count = Mathf.Min(commandedDegrees.Length, Rotators.Length);
            for (int i = 0; i < count; i++)
            {
                if (Rotators[i] == null) continue;
                Rotators[i].localRotation = Quaternion.Euler(0f, 0f, commandedDegrees[i]);
            }
        }

        public void AlignJawsTo(Quaternion objectWorldRotation)
        {
            if (JawPivot == null || Tool == null) return;

            Vector3 approach = Tool.forward;
            Vector3 ownRight = Vector3.ProjectOnPlane(Tool.right, approach);
            Vector3 objectRight = Vector3.ProjectOnPlane(objectWorldRotation * Vector3.right, approach);

            if (ownRight.sqrMagnitude < 1e-6f || objectRight.sqrMagnitude < 1e-6f) return;

            float angle = Vector3.SignedAngle(ownRight, objectRight, approach);
            JawPivot.localRotation = Quaternion.AngleAxis(angle, Vector3.forward);
        }

        public void ResetJaws()
        {
            if (JawPivot != null) JawPivot.localRotation = Quaternion.identity;
        }

        public void SetGripperOpening(float opening01)
        {
            _fingerClosed = MathUtil.Clamp01(1f - opening01);
            float offset = Mathf.Lerp(FingerClosedOffset, FingerOpenOffset, MathUtil.Clamp01(opening01));
            if (FingerLeft != null) FingerLeft.localPosition = new Vector3(-offset, 0f, 0f);
            if (FingerRight != null) FingerRight.localPosition = new Vector3(offset, 0f, 0f);
        }

        public float GripperOpening01
        {
            get { return 1f - _fingerClosed; }
        }

        public Pose3 ToWorldPose(Pose3 localPose)
        {
            if (Root == null) return localPose;
            Vector3 worldPos = Root.TransformPoint(localPose.UnityPosition);
            Quaternion worldRot = Root.rotation * localPose.UnityRotation;
            Mat4 rot = Mat4.FromUnityMatrix(Matrix4x4.Rotate(worldRot));
            return new Pose3(Vec3.FromUnity(worldPos), rot);
        }

        public Pose3 ReadToolPoseFromTransforms()
        {
            if (Tool == null) return Pose3.Identity;
            Mat4 m = Mat4.FromUnityMatrix(Tool.localToWorldMatrix);
            return Pose3.FromMatrix(m);
        }

        public float VerifyAgainstChain(DHChain chain, float[] commandedDegrees)
        {
            Pose3 fromMath = ToWorldPose(chain.ComputeToolPose(commandedDegrees));
            Pose3 fromScene = ReadToolPoseFromTransforms();
            return Vec3.Distance(fromMath.Position, fromScene.Position);
        }
    }
}

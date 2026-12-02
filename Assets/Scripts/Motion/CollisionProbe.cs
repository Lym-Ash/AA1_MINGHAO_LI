using AA1.Core;
using AA1.Kinematics;
using UnityEngine;

namespace AA1.Motion
{

    public struct CollisionBox
    {
        public Vec3 Center;
        public Vec3 HalfExtents;
        public Mat4 Rotation;

        public bool InflateForCarried;

        public bool IsGround;

        public bool IsCrate;

        public static CollisionBox Crate(Vec3 center, Mat4 rotation, Vec3 halfExtents)
        {
            CollisionBox box;
            box.Center = center;
            box.Rotation = rotation;
            box.HalfExtents = halfExtents;
            box.InflateForCarried = false;
            box.IsGround = false;
            box.IsCrate = true;
            return box;
        }

        public static CollisionBox FromCollider(BoxCollider collider)
        {
            Transform t = collider.transform;
            Vector3 scale = t.lossyScale;
            Vector3 worldCenter = t.TransformPoint(collider.center);
            Vector3 half = new Vector3(
                Mathf.Abs(collider.size.x * scale.x) * 0.5f,
                Mathf.Abs(collider.size.y * scale.y) * 0.5f,
                Mathf.Abs(collider.size.z * scale.z) * 0.5f);

            CollisionBox box;
            box.Center = Vec3.FromUnity(worldCenter);
            box.HalfExtents = Vec3.FromUnity(half);
            box.Rotation = Mat4.FromUnityMatrix(Matrix4x4.Rotate(t.rotation));
            ObstacleTag tag = collider.GetComponent<ObstacleTag>();
            box.InflateForCarried = tag != null && tag.InflateForCarried;
            box.IsGround = tag != null && tag.IsGround;
            box.IsCrate = collider.GetComponent<CrateTag>() != null;
            return box;
        }
    }

    public struct CarriedVolume
    {
        public bool Active;
        public Vec3 LocalCenter;
        public Mat4 LocalRotation;
        public Vec3 HalfExtents;

        public static readonly CarriedVolume None = new CarriedVolume { Active = false };
    }

    public static class CollisionProbe
    {

        public const float ContactTolerance = 0.012f;

        public static bool BoxesOverlap(Vec3 centerA, Mat4 rotationA, Vec3 halfA,
                                        Vec3 centerB, Mat4 rotationB, Vec3 halfB, float tolerance)
        {
            Vec3 a0 = rotationA.Column(0);
            Vec3 a1 = rotationA.Column(1);
            Vec3 a2 = rotationA.Column(2);
            Vec3 b0 = rotationB.Column(0);
            Vec3 b1 = rotationB.Column(1);
            Vec3 b2 = rotationB.Column(2);

            float halfTolerance = tolerance * 0.5f;
            Vec3 ea = Shrink(halfA, halfTolerance);
            Vec3 eb = Shrink(halfB, halfTolerance);
            Vec3 d = centerB - centerA;

            if (SeparatedBy(a0, d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(a1, d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(a2, d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(b0, d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(b1, d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(b2, d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;

            if (SeparatedBy(Vec3.Cross(a0, b0), d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(Vec3.Cross(a0, b1), d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(Vec3.Cross(a0, b2), d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(Vec3.Cross(a1, b0), d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(Vec3.Cross(a1, b1), d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(Vec3.Cross(a1, b2), d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(Vec3.Cross(a2, b0), d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(Vec3.Cross(a2, b1), d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;
            if (SeparatedBy(Vec3.Cross(a2, b2), d, a0, a1, a2, ea, b0, b1, b2, eb)) return false;

            return true;
        }

        private static bool SeparatedBy(Vec3 axis, Vec3 d,
                                        Vec3 a0, Vec3 a1, Vec3 a2, Vec3 ea,
                                        Vec3 b0, Vec3 b1, Vec3 b2, Vec3 eb)
        {
            float len = axis.Magnitude;
            if (len < 1e-6f) return false;
            Vec3 n = axis / len;

            float ra = Mathf.Abs(Vec3.Dot(n, a0)) * ea.x
                     + Mathf.Abs(Vec3.Dot(n, a1)) * ea.y
                     + Mathf.Abs(Vec3.Dot(n, a2)) * ea.z;

            float rb = Mathf.Abs(Vec3.Dot(n, b0)) * eb.x
                     + Mathf.Abs(Vec3.Dot(n, b1)) * eb.y
                     + Mathf.Abs(Vec3.Dot(n, b2)) * eb.z;

            float distance = Mathf.Abs(Vec3.Dot(n, d));
            return distance > ra + rb;
        }

        public static bool BoxesOverlap(Vec3 centerA, Mat4 rotationA, Vec3 halfA,
                                        CollisionBox other, float tolerance)
        {
            return BoxesOverlap(centerA, rotationA, halfA, other.Center, other.Rotation,
                                other.HalfExtents, tolerance);
        }

        private static Vec3 Shrink(Vec3 half, float tolerance)
        {
            return new Vec3(
                Mathf.Max(0f, half.x - tolerance),
                Mathf.Max(0f, half.y - tolerance),
                Mathf.Max(0f, half.z - tolerance));
        }

        private static bool PointInside(Vec3 point, Mat4 inverseFrame, Vec3 frameCenter, Vec3 halfExtents)
        {
            Vec3 local = inverseFrame.TransformPoint(point - frameCenter);
            return Mathf.Abs(local.x) <= halfExtents.x
                && Mathf.Abs(local.y) <= halfExtents.y
                && Mathf.Abs(local.z) <= halfExtents.z;
        }

        private static Vec3 Corner(int index, Vec3 half)
        {
            return new Vec3(
                (index & 1) == 0 ? -half.x : half.x,
                (index & 2) == 0 ? -half.y : half.y,
                (index & 4) == 0 ? -half.z : half.z);
        }

        public static bool CarriedVolumeCollides(Mat4 toolMatrix, CarriedVolume carried,
                                                 CollisionBox[] boxes, float tolerance, out int hitBox)
        {
            hitBox = -1;
            if (!carried.Active || boxes == null) return false;

            Vec3 center = toolMatrix.TransformPoint(carried.LocalCenter);
            Mat4 rotation = new Mat4(
                Mat4.Identity.R0, Mat4.Identity.R1, Mat4.Identity.R2, Vec3.Zero);

            Mat4 toolRotation = new Mat4(toolMatrix.R0, toolMatrix.R1, toolMatrix.R2, Vec3.Zero);
            rotation = toolRotation * carried.LocalRotation;

            for (int k = 0; k < boxes.Length; k++)
            {
                if (BoxesOverlap(center, rotation, carried.HalfExtents, boxes[k], tolerance))
                {
                    hitBox = k;
                    return true;
                }
            }
            return false;
        }

        public static float SignedDistancePointToBox(Vec3 point, CollisionBox box)
        {
            Vec3 local = box.Rotation.InverseRigid().TransformPoint(point - box.Center);

            bool inside = Mathf.Abs(local.x) <= box.HalfExtents.x
                       && Mathf.Abs(local.y) <= box.HalfExtents.y
                       && Mathf.Abs(local.z) <= box.HalfExtents.z;

            Vec3 clamped = new Vec3(
                MathUtil.Clamp(local.x, -box.HalfExtents.x, box.HalfExtents.x),
                MathUtil.Clamp(local.y, -box.HalfExtents.y, box.HalfExtents.y),
                MathUtil.Clamp(local.z, -box.HalfExtents.z, box.HalfExtents.z));

            if (!inside)
            {
                return Vec3.Distance(local, clamped);
            }

            float dx = box.HalfExtents.x - Mathf.Abs(local.x);
            float dy = box.HalfExtents.y - Mathf.Abs(local.y);
            float dz = box.HalfExtents.z - Mathf.Abs(local.z);
            return -Mathf.Min(dx, Mathf.Min(dy, dz));
        }

        public static bool CapsuleHitsBox(Vec3 a, Vec3 b, float radius, CollisionBox box, float step = 0.02f)
        {
            float length = Vec3.Distance(a, b);
            int samples = Mathf.Max(1, Mathf.CeilToInt(length / Mathf.Max(0.005f, step)));

            for (int i = 0; i <= samples; i++)
            {
                float t = samples == 0 ? 0f : (float)i / samples;
                Vec3 p = Vec3.Lerp(a, b, t);
                if (SignedDistancePointToBox(p, box) <= radius)
                {
                    return true;
                }
            }
            return false;
        }

        public static bool ArmCollides(DHChain chain, float[] angles, Vec3[] jointPoints,
                                       CollisionBox[] boxes, float linkRadius, out int hitSegment)
        {
            return ArmCollides(chain, angles, jointPoints, boxes, linkRadius, linkRadius, out hitSegment);
        }

        public static bool ArmCollides(DHChain chain, float[] angles, Vec3[] jointPoints,
                                       CollisionBox[] boxes, float linkRadius, float lastSegmentRadius,
                                       out int hitSegment)
        {
            int ignored;
            return ArmCollides(chain, angles, jointPoints, boxes, linkRadius, lastSegmentRadius,
                               out hitSegment, out ignored);
        }

        public static bool ArmCollides(DHChain chain, float[] angles, Vec3[] jointPoints,
                                       CollisionBox[] boxes, float linkRadius, float lastSegmentRadius,
                                       out int hitSegment, out int hitBox)
        {
            hitSegment = -1;
            hitBox = -1;
            if (boxes == null || boxes.Length == 0) return false;

            int last = jointPoints.Length - 2;
            for (int seg = 0; seg < jointPoints.Length - 1; seg++)
            {
                Vec3 a = jointPoints[seg];
                Vec3 b = jointPoints[seg + 1];

                for (int k = 0; k < boxes.Length; k++)
                {

                    if (boxes[k].IsGround && seg == 0) continue;

                    bool vertical = boxes[k].InflateForCarried;

                    if (!vertical && !boxes[k].IsGround && seg == last) continue;

                    float radius = vertical ? linkRadius : RobotDefinition.LinkRadius;

                    if (CapsuleHitsBox(a, b, radius, boxes[k]))
                    {
                        hitSegment = seg;
                        hitBox = k;
                        return true;
                    }
                }
            }
            return false;
        }

        public static bool IsConfigurationFree(DHChain chain, float[] angles, CollisionBox[] boxes, float linkRadius)
        {
            return IsConfigurationFree(chain, angles, boxes, linkRadius, linkRadius);
        }

        public static bool CarriedSphereCollides(Vec3 gripPoint, float crateRadius, CollisionBox[] boxes,
                                                 out int hitBox)
        {
            hitBox = -1;
            if (boxes == null) return false;

            for (int k = 0; k < boxes.Length; k++)
            {
                if (!boxes[k].InflateForCarried) continue;
                if (SignedDistancePointToBox(gripPoint, boxes[k]) <= crateRadius)
                {
                    hitBox = k;
                    return true;
                }
            }
            return false;
        }

        public static bool IsConfigurationFree(DHChain chain, float[] angles, CollisionBox[] boxes,
                                               float linkRadius, float lastSegmentRadius)
        {
            return IsConfigurationFree(chain, angles, boxes, linkRadius, lastSegmentRadius, CarriedVolume.None);
        }

        public static bool IsConfigurationFree(DHChain chain, float[] angles, CollisionBox[] boxes,
                                               float linkRadius, float lastSegmentRadius, CarriedVolume carried)
        {
            Vec3[] points = chain.ComputeJointPoints(angles);
            int hit;
            if (ArmCollides(chain, angles, points, boxes, linkRadius, lastSegmentRadius, out hit)) return false;

            if (carried.Active && boxes != null && boxes.Length > 0)
            {
                int crateBox;
                if (CarriedVolumeCollides(chain.ComputeToolMatrix(angles), carried, boxes, ContactTolerance, out crateBox))
                {
                    return false;
                }
            }
            return true;
        }
    }
}

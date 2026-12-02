using System;

namespace AA1.Core
{

    public struct Vec3 : IEquatable<Vec3>
    {
        public float x;
        public float y;
        public float z;

        public Vec3(float x, float y, float z)
        {
            this.x = x;
            this.y = y;
            this.z = z;
        }

        public static readonly Vec3 Zero = new Vec3(0f, 0f, 0f);
        public static readonly Vec3 One = new Vec3(1f, 1f, 1f);
        public static readonly Vec3 UnitX = new Vec3(1f, 0f, 0f);
        public static readonly Vec3 UnitY = new Vec3(0f, 1f, 0f);
        public static readonly Vec3 UnitZ = new Vec3(0f, 0f, 1f);

        public float this[int index]
        {
            get
            {
                switch (index)
                {
                    case 0: return x;
                    case 1: return y;
                    case 2: return z;
                    default: throw new IndexOutOfRangeException("Componente de Vec3 fuera de rango: " + index);
                }
            }
            set
            {
                switch (index)
                {
                    case 0: x = value; break;
                    case 1: y = value; break;
                    case 2: z = value; break;
                    default: throw new IndexOutOfRangeException("Componente de Vec3 fuera de rango: " + index);
                }
            }
        }

        public float SqrMagnitude
        {
            get { return x * x + y * y + z * z; }
        }

        public float Magnitude
        {
            get { return (float)Math.Sqrt(x * x + y * y + z * z); }
        }

        public static Vec3 operator +(Vec3 a, Vec3 b)
        {
            return new Vec3(a.x + b.x, a.y + b.y, a.z + b.z);
        }

        public static Vec3 operator -(Vec3 a, Vec3 b)
        {
            return new Vec3(a.x - b.x, a.y - b.y, a.z - b.z);
        }

        public static Vec3 operator -(Vec3 a)
        {
            return new Vec3(-a.x, -a.y, -a.z);
        }

        public static Vec3 operator *(Vec3 a, float s)
        {
            return new Vec3(a.x * s, a.y * s, a.z * s);
        }

        public static Vec3 operator *(float s, Vec3 a)
        {
            return new Vec3(a.x * s, a.y * s, a.z * s);
        }

        public static Vec3 operator /(Vec3 a, float s)
        {
            return new Vec3(a.x / s, a.y / s, a.z / s);
        }

        public static float Dot(Vec3 a, Vec3 b)
        {
            return a.x * b.x + a.y * b.y + a.z * b.z;
        }

        public static Vec3 Cross(Vec3 a, Vec3 b)
        {
            return new Vec3(
                a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x);
        }

        public Vec3 Normalized
        {
            get
            {
                float m = Magnitude;
                return m < 1e-8f ? Zero : new Vec3(x / m, y / m, z / m);
            }
        }

        public static Vec3 Lerp(Vec3 a, Vec3 b, float t)
        {
            t = t < 0f ? 0f : (t > 1f ? 1f : t);
            return new Vec3(
                a.x + (b.x - a.x) * t,
                a.y + (b.y - a.y) * t,
                a.z + (b.z - a.z) * t);
        }

        public static float Distance(Vec3 a, Vec3 b)
        {
            return (a - b).Magnitude;
        }

        public UnityEngine.Vector3 ToUnity()
        {
            return new UnityEngine.Vector3(x, y, z);
        }

        public static Vec3 FromUnity(UnityEngine.Vector3 v)
        {
            return new Vec3(v.x, v.y, v.z);
        }

        public bool Equals(Vec3 other)
        {
            return x == other.x && y == other.y && z == other.z;
        }

        public override bool Equals(object obj)
        {
            return obj is Vec3 other && Equals(other);
        }

        public override int GetHashCode()
        {
            unchecked
            {
                int h = x.GetHashCode();
                h = (h * 397) ^ y.GetHashCode();
                h = (h * 397) ^ z.GetHashCode();
                return h;
            }
        }

        public override string ToString()
        {
            return string.Format("({0:F4}, {1:F4}, {2:F4})", x, y, z);
        }
    }
}

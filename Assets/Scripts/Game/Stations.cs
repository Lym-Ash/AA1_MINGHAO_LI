using AA1.Core;

namespace AA1.Game
{

    public static class Stations
    {

        public static readonly float[] Pick = { -60f, 55f, -80f, 25f, -60f };

        public static readonly float[] DropNear = { 47f, 55f, -80f, 25f, -18f };

        public static readonly float[] DropMiddle = { 65f, 55f, -80f, 25f, 0f };

        public static readonly float[] DropFar = { 83f, 55f, -80f, 25f, 18f };

        public static float[] PickCopy()
        {
            return Copy(Pick);
        }

        public static float[] DropCopy(int slot)
        {
            switch (slot)
            {
                case 0: return Copy(DropNear);
                case 1: return Copy(DropMiddle);
                default: return Copy(DropFar);
            }
        }

        private static float[] Copy(float[] source)
        {
            float[] copy = new float[source.Length];
            System.Array.Copy(source, copy, source.Length);
            return copy;
        }
    }
}

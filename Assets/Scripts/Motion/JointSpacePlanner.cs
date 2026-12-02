using System.Collections.Generic;
using AA1.Core;
using AA1.Kinematics;
using UnityEngine;

namespace AA1.Motion
{

    public static class JointSpacePlanner
    {
        public class Result
        {
            public bool Success;
            public List<float[]> Path = new List<float[]>();
            public int Iterations;
            public float Cost;
            public string Message;
        }

        public const float RouteResolutionDegrees = 1.5f;

        public const float RandomTreeStepDegrees = 9f;

        public const int RandomTreeMaxIterations = 2400;
        public const int RandomTreeBudgetMilliseconds = 800;

        public const int RandomTreeSeed = 20251201;

        private static readonly float[][] Vias =
        {
            new float[] { 0f,   0f,  0f,  0f, 0f },
            new float[] { 0f,  25f,  0f,  0f, 0f },
            new float[] { 0f,  45f,  0f,  0f, 0f },
            new float[] { 0f,  25f, 20f,  0f, 0f },
            new float[] { 0f,  60f,  0f,  0f, 0f },
        };

        public static Result Plan(DHChain chain, CollisionBox[] obstacles, float linkRadius,
                                  float[] start, float[] goal)
        {
            return Plan(chain, obstacles, linkRadius, linkRadius, CarriedVolume.None, start, goal);
        }

        public static Result Plan(DHChain chain, CollisionBox[] obstacles, float linkRadius, float lastSegmentRadius,
                                  CarriedVolume carried, float[] start, float[] goal)
        {
            Result result = new Result();

            if (start == null || goal == null || start.Length != goal.Length)
            {
                result.Message = "Configuraciones de inicio o fin invalidas.";
                return result;
            }

            if (!IsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, goal))
            {
                result.Message = "La configuracion destino esta en colision.";
                return result;
            }

            if (!IsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, start))
            {
                result.Message = "La configuracion de origen esta en colision.";
                return result;
            }

            if (SegmentIsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, start, goal, RouteResolutionDegrees))
            {
                result.Success = true;
                result.Path.Add(Copy(start));
                result.Path.Add(Copy(goal));
                result.Cost = Distance(start, goal);
                result.Message = "Trayectoria directa sin obstaculos.";
                return result;
            }

            for (int v = 0; v < Vias.Length; v++)
            {
                float[] via = new float[start.Length];
                for (int i = 0; i < via.Length; i++)
                {
                    via[i] = (start[i] + goal[i]) * 0.5f + Vias[v][i];
                    via[i] = chain.Joint(i).ClampAngle(via[i]);
                }

                if (!IsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, via)) continue;
                if (!SegmentIsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, start, via, RouteResolutionDegrees)) continue;
                if (!SegmentIsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, via, goal, RouteResolutionDegrees)) continue;

                result.Success = true;
                result.Path.Add(Copy(start));
                result.Path.Add(via);
                result.Path.Add(Copy(goal));
                result.Cost = Distance(start, via) + Distance(via, goal);
                result.Message = "Trayectoria con un punto intermedio para rodear el obstaculo.";
                return result;
            }

            result.Message = "No se encontro trayectoria libre.";
            return result;
        }

        public static Result PlanRoute(DHChain chain, CollisionBox[] obstacles, float linkRadius, float lastSegmentRadius,
                                       CarriedVolume carried, float[] start, float[] goal)
        {
            Result direct = Plan(chain, obstacles, linkRadius, lastSegmentRadius, carried, start, goal);
            if (direct.Success) return direct;

            if (start == null || goal == null || start.Length != goal.Length)
            {
                return direct;
            }

            if (!IsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, goal))
            {
                direct.Message = "La configuracion destino esta en colision.";
                return direct;
            }

            if (!IsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, start))
            {
                direct.Message = "La configuracion de origen esta en colision.";
                return direct;
            }

            Result retreat = TryRetreatPoses(chain, obstacles, linkRadius, lastSegmentRadius, carried, start, goal);
            if (retreat.Success) return retreat;

            Result tree = PlanRandomTree(chain, obstacles, linkRadius, lastSegmentRadius, carried, start, goal);
            if (tree.Success) return tree;

            Result result = new Result();
            result.Iterations = tree.Iterations;
            result.Message = "No se encontro una ruta libre hacia ese destino.";
            return result;
        }

        public static bool PathIsFree(DHChain chain, CollisionBox[] obstacles, float linkRadius, float lastSegmentRadius,
                                      CarriedVolume carried, List<float[]> path, float resolutionDegrees)
        {
            if (path == null || path.Count < 2) return false;

            for (int i = 0; i < path.Count - 1; i++)
            {
                if (path[i] == null || path[i + 1] == null) return false;
                if (!SegmentIsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, path[i], path[i + 1], resolutionDegrees))
                {
                    return false;
                }
            }
            return true;
        }

        private static Result TryRetreatPoses(DHChain chain, CollisionBox[] obstacles, float linkRadius, float lastSegmentRadius,
                                              CarriedVolume carried, float[] start, float[] goal)
        {
            List<float[]> candidates = new List<float[]>(10);

            candidates.Add(RobotDefinition.StandbyPose());
            candidates.Add(RobotDefinition.HomePose());

            float middleBase = (start[0] + goal[0]) * 0.5f;
            float[] bases = { start[0], middleBase, goal[0], 0f };
            for (int i = 0; i < bases.Length; i++)
            {
                float[] raised = new float[start.Length];
                raised[0] = bases[i];
                raised[1] = 112f;
                raised[2] = -80f;
                raised[3] = 25f;
                for (int j = 4; j < raised.Length; j++) raised[j] = goal[j];
                candidates.Add(raised);
            }

            Result result = new Result();
            for (int i = 0; i < candidates.Count; i++)
            {
                float[] via = candidates[i];
                if (!IsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, via)) continue;

                result.Path.Clear();
                result.Path.Add(Copy(start));
                result.Path.Add(via);
                result.Path.Add(Copy(goal));

                if (!PathIsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, result.Path, RouteResolutionDegrees))
                {
                    continue;
                }

                result.Success = true;
                result.Cost = Distance(start, via) + Distance(via, goal);
                result.Message = "Ruta en dos etapas: primero repliega el brazo y luego va al destino.";
                return result;
            }

            result.Path.Clear();
            return result;
        }

        private static Result PlanRandomTree(DHChain chain, CollisionBox[] obstacles, float linkRadius, float lastSegmentRadius,
                                             CarriedVolume carried, float[] start, float[] goal)
        {
            Result result = new Result();
            List<float[]> tree = new List<float[]>(512);
            List<int> parents = new List<int>(512);
            tree.Add(Copy(start));
            parents.Add(-1);

            System.Random rng = new System.Random(RandomTreeSeed);
            System.Diagnostics.Stopwatch clock = System.Diagnostics.Stopwatch.StartNew();

            for (int iteration = 0; iteration < RandomTreeMaxIterations; iteration++)
            {
                if (clock.ElapsedMilliseconds > RandomTreeBudgetMilliseconds) break;
                result.Iterations = iteration + 1;

                float[] target = (iteration % 6 == 0) ? Copy(goal) : RandomSample(chain, rng);
                int nearest = Nearest(tree, target);
                float[] candidate = Steer(tree[nearest], target, RandomTreeStepDegrees);
                chain.ClampToLimits(candidate);

                if (!IsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, candidate)) continue;
                if (!SegmentIsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, tree[nearest], candidate, RouteResolutionDegrees)) continue;

                tree.Add(candidate);
                parents.Add(nearest);

                bool reachesGoal = MaxMetric(candidate, goal) <= RandomTreeStepDegrees * 1.5f
                                   && SegmentIsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, candidate, goal, RouteResolutionDegrees);
                if (!reachesGoal) continue;

                List<float[]> path = new List<float[]>(64);
                path.Add(Copy(goal));
                for (int index = tree.Count - 1; index >= 0; index = parents[index]) path.Add(tree[index]);
                path.Reverse();

                List<float[]> smoothed = SmoothPath(chain, obstacles, linkRadius, lastSegmentRadius, carried, path);
                if (PathIsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, smoothed, RouteResolutionDegrees))
                {
                    result.Path = smoothed;
                }
                else
                {
                    result.Path = path;
                }

                result.Success = true;
                result.Cost = PathLength(result.Path);
                result.Message = "Ruta encontrada rodeando los obstaculos (busqueda en el espacio articular).";
                return result;
            }

            result.Message = "No se encontro una ruta libre.";
            return result;
        }

        private static List<float[]> SmoothPath(DHChain chain, CollisionBox[] obstacles, float linkRadius, float lastSegmentRadius,
                                                CarriedVolume carried, List<float[]> path)
        {
            if (path.Count < 3) return path;

            List<float[]> result = new List<float[]>(path.Count);
            result.Add(path[0]);

            const int lookahead = 10;
            int index = 0;
            while (index < path.Count - 1)
            {
                int next = index + 1;
                int last = Mathf.Min(path.Count - 1, index + lookahead);
                for (int candidate = last; candidate > index + 1; candidate--)
                {
                    if (SegmentIsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, path[index], path[candidate], 3f))
                    {
                        next = candidate;
                        break;
                    }
                }
                result.Add(path[next]);
                index = next;
            }

            return result;
        }

        private static bool SegmentIsFree(DHChain chain, CollisionBox[] obstacles, float linkRadius,
                                          float lastSegmentRadius, CarriedVolume carried,
                                          float[] a, float[] b, float resolutionDegrees)
        {
            float dist = Distance(a, b);
            int steps = Mathf.Max(2, Mathf.CeilToInt(dist / Mathf.Max(0.25f, resolutionDegrees)));
            float[] sample = new float[a.Length];

            for (int s = 1; s < steps; s++)
            {
                float t = s / (float)steps;
                for (int i = 0; i < sample.Length; i++) sample[i] = Mathf.Lerp(a[i], b[i], t);
                if (!IsFree(chain, obstacles, linkRadius, lastSegmentRadius, carried, sample)) return false;
            }
            return true;
        }

        private static float Distance(float[] a, float[] b)
        {
            float sum = 0f;
            for (int i = 0; i < a.Length; i++)
            {
                float d = b[i] - a[i];
                sum += d * d;
            }
            return Mathf.Sqrt(sum);
        }

        private static float PathLength(List<float[]> path)
        {
            float sum = 0f;
            for (int i = 0; i < path.Count - 1; i++) sum += Distance(path[i], path[i + 1]);
            return sum;
        }

        public static bool IsFree(DHChain chain, CollisionBox[] obstacles, float linkRadius, float[] angles)
        {
            return IsFree(chain, obstacles, linkRadius, linkRadius, angles);
        }

        public static bool IsFree(DHChain chain, CollisionBox[] obstacles, float linkRadius,
                                  float lastSegmentRadius, float[] angles)
        {
            return IsFree(chain, obstacles, linkRadius, lastSegmentRadius, CarriedVolume.None, angles);
        }

        public static bool IsFree(DHChain chain, CollisionBox[] obstacles, float linkRadius,
                                  float lastSegmentRadius, CarriedVolume carried, float[] angles)
        {
            if (obstacles == null || obstacles.Length == 0) return true;
            return CollisionProbe.IsConfigurationFree(chain, angles, obstacles, linkRadius, lastSegmentRadius, carried);
        }

        public static bool EdgeIsFree(DHChain chain, CollisionBox[] obstacles, float linkRadius,
                                      float[] from, float[] to, float resolutionDegrees = 1.5f)
        {
            return EdgeIsFree(chain, obstacles, linkRadius, linkRadius, from, to, resolutionDegrees);
        }

        public static bool EdgeIsFree(DHChain chain, CollisionBox[] obstacles, float linkRadius,
                                      float lastSegmentRadius, float[] from, float[] to,
                                      float resolutionDegrees = 1.5f)
        {
            return EdgeIsFree(chain, obstacles, linkRadius, lastSegmentRadius, CarriedVolume.None, from, to, resolutionDegrees);
        }

        public static bool EdgeIsFree(DHChain chain, CollisionBox[] obstacles, float linkRadius,
                                      float lastSegmentRadius, CarriedVolume carried, float[] from, float[] to,
                                      float resolutionDegrees = 1.5f)
        {
            if (obstacles == null || obstacles.Length == 0) return true;

            float distance = MaxMetric(from, to);
            int steps = Mathf.Max(1, Mathf.CeilToInt(distance / Mathf.Max(0.25f, resolutionDegrees)));
            float[] probe = new float[from.Length];

            for (int s = 0; s <= steps; s++)
            {
                float t = (float)s / steps;
                for (int j = 0; j < from.Length; j++)
                {
                    probe[j] = MathUtil.LerpUnclamped(from[j], to[j], t);
                }
                if (!CollisionProbe.IsConfigurationFree(chain, probe, obstacles, linkRadius, lastSegmentRadius, carried))
                {
                    return false;
                }
            }
            return true;
        }

        private static float MaxMetric(float[] a, float[] b)
        {
            float max = 0f;
            for (int i = 0; i < a.Length; i++)
            {
                float d = Mathf.Abs(a[i] - b[i]);
                if (d > max) max = d;
            }
            return max;
        }

        private static int Nearest(List<float[]> tree, float[] sample)
        {
            int best = 0;
            float bestDistance = float.MaxValue;
            for (int i = 0; i < tree.Count; i++)
            {
                float d = 0f;
                for (int j = 0; j < sample.Length; j++)
                {
                    float diff = tree[i][j] - sample[j];
                    d += diff * diff;
                }
                if (d < bestDistance)
                {
                    bestDistance = d;
                    best = i;
                }
            }
            return best;
        }

        private static float[] Steer(float[] from, float[] toward, float stepDegrees)
        {
            float[] result = new float[from.Length];
            float maxDelta = 0f;
            for (int i = 0; i < from.Length; i++)
            {
                float d = toward[i] - from[i];
                result[i] = d;
                if (Mathf.Abs(d) > maxDelta) maxDelta = Mathf.Abs(d);
            }

            if (maxDelta < 1e-5f)
            {
                return Copy(from);
            }

            float scale = Mathf.Min(1f, stepDegrees / maxDelta);
            float[] output = new float[from.Length];
            for (int i = 0; i < from.Length; i++)
            {
                output[i] = from[i] + result[i] * scale;
            }
            return output;
        }

        private static float[] RandomSample(DHChain chain, System.Random rng)
        {
            float[] sample = new float[chain.JointCount];
            for (int i = 0; i < sample.Length; i++)
            {
                DHParameter joint = chain.Joint(i);
                sample[i] = (float)(joint.MinDeg + rng.NextDouble() * (joint.MaxDeg - joint.MinDeg));
            }
            return sample;
        }

        private static float[] Copy(float[] source)
        {
            float[] copy = new float[source.Length];
            System.Array.Copy(source, copy, source.Length);
            return copy;
        }
    }
}

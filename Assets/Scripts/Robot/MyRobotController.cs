using System.Collections.Generic;
using AA1.Core;
using AA1.Kinematics;
using AA1.Motion;
using UnityEngine;

namespace AA1.Robot
{
    public enum RobotControlMode
    {
        Manual,
        Asistido
    }

    public class MyRobotController : MonoBehaviour
    {
        [Header("Referencias")]
        [Tooltip("Representación visual del brazo (jerarquía de Transform).")]
        public RobotRig Rig;

        [Header("Colisión")]
        [Tooltip("Si está activo, el brazo no puede atravesar los obstáculos: el movimiento se detiene al contacto.")]
        public bool CollisionGuardEnabled = true;

        [Tooltip("Radio de los eslabones usado por el modelo de colisión (m).")]
        public float LinkRadius = RobotDefinition.LinkRadius;

        [Tooltip("Margen de seguridad añadido al planificar, para que la ruta no roce los obstáculos.")]
        public float PlanningMargin = RobotDefinition.PlanningMargin;

        [Tooltip("Cajas estáticas de la escena (paredes, pilares, mesas).")]
        public CollisionBox[] Obstacles = new CollisionBox[0];

        [Header("Agarre")]
        [Tooltip("Distancia máxima entre el TCP y el objeto para poder agarrarlo (m).")]
        public float GrabRadius = 0.18f;

        [Tooltip("Tiempo que tarda la pinza en abrirse o cerrarse por completo (s).")]
        public float GripperTravelSeconds = 0.22f;

        [Header("Movimiento manual")]
        [Tooltip("Velocidad de las articulaciones cuando se controlan a mano (grados/s).")]
        public float JogDegreesPerSecond = 45f;

        [Tooltip("Escala de velocidad de los movimientos automaticos (1 = maxima).")]
        public float MotionSpeedScale = 1.0f;

        private DHChain _chain;
        private JointLimiter _joints;
        private Transform _heldObject;
        private TimedJointPath _path;
        private bool _blocked;
        private float _gripperTarget = 1f;
        private float _gripperCurrent = 1f;

        private CarriedVolume _carried = CarriedVolume.None;
        private CollisionBox[] _dynamicBoxes = new CollisionBox[0];
        private CollisionBox[] _combined = new CollisionBox[0];
        private bool _combinedDirty = true;

        public DHChain Chain { get { return _chain; } }
        public JointLimiter Joints { get { return _joints; } }
        public int JointCount { get { return _chain != null ? _chain.JointCount : 0; } }
        public bool IsCarrying { get { return _heldObject != null; } }
        public Transform HeldObject { get { return _heldObject; } }

        public float LastSegmentRadius
        {
            get { return LinkRadius; }
        }
        public bool BlockedByCollision { get { return _blocked; } }
        public bool HasPlan { get { return _path != null; } }
        public RobotControlMode Mode { get; set; }
        public float GripperOpening { get { return _gripperCurrent; } }

        public bool IsIdle
        {
            get { return _joints != null && _joints.IsSettled() && _path == null; }
        }

        private void Awake()
        {
            _chain = RobotDefinition.CreateChain();
            _joints = new JointLimiter(_chain.Joints);

            if (Rig == null) Rig = GetComponentInChildren<RobotRig>();
            if (Rig != null)
            {
                float[] home = RobotDefinition.HomePose();
                _joints.SnapTo(home);
                Rig.ApplyJointAngles(_joints.Angles);
                Rig.SetGripperOpening(_gripperCurrent);
            }

            Mode = RobotControlMode.Manual;
        }

        private void Update()
        {
            float dt = Time.deltaTime;

            UpdateGripper(dt);

            float[] before = _joints.CopyAngles();

            if (_path != null)
            {

                _path.Advance(dt);
                _path.Sample(_joints.Angles);
                if (_path.IsFinished)
                {
                    _joints.SetTargets(_joints.Angles);
                    for (int i = 0; i < _joints.JointCount; i++) _joints.Velocities[i] = 0f;
                    _path = null;
                }
            }
            else
            {
                _joints.Step(dt);
            }

            CollisionBox[] activeObstacles = CombinedObstacles();
            if (CollisionGuardEnabled && activeObstacles.Length > 0)
            {
                float guardRadius = LinkRadius + PlanningMargin;
                bool hitting = !CollisionProbe.IsConfigurationFree(_chain, _joints.Angles, activeObstacles,
                                                                   guardRadius, guardRadius, _carried);

                if (hitting)
                {
                    _joints.RestoreAngles(before);
                    _blocked = true;
                    _path = null;
                }
                else
                {
                    _blocked = false;
                }
            }
            else
            {
                _blocked = false;
            }

            if (Rig != null)
            {
                Rig.ApplyJointAngles(_joints.Angles);
            }
        }

        private void UpdateGripper(float dt)
        {
            float step = GripperTravelSeconds <= 0.001f ? 1f : dt / GripperTravelSeconds;
            _gripperCurrent = Mathf.MoveTowards(_gripperCurrent, _gripperTarget, step);
            if (Rig != null) Rig.SetGripperOpening(_gripperCurrent);
        }

        public Pose3 GetToolPose()
        {
            return _chain.ComputeToolPose(_joints.Angles);
        }

        public Pose3 GetToolWorldPose()
        {
            if (Rig == null) return GetToolPose();
            return Rig.ToWorldPose(GetToolPose());
        }

        public Vector3[] GetWorldJointPoints()
        {
            Vec3[] local = _chain.ComputeJointPoints(_joints.Angles);
            Vector3[] world = new Vector3[local.Length];
            for (int i = 0; i < local.Length; i++)
            {
                world[i] = Rig != null ? Rig.Root.TransformPoint(local[i].ToUnity()) : local[i].ToUnity();
            }
            return world;
        }

        public float GetJointAngle(int index)
        {
            return _joints.Angles[index];
        }

        public float GetJointTarget(int index)
        {
            return _joints.Targets[index];
        }

        public float[] GetJointAngles()
        {
            return _joints.CopyAngles();
        }

        public float NormalizedSpeed()
        {
            return _joints.NormalizedSpeed();
        }

        public void SetJointTarget(int index, float degrees)
        {
            CancelPlan();
            _joints.SetTarget(index, degrees);
        }

        public void JogJoint(int index, float deltaDegrees)
        {
            CancelPlan();
            _joints.AddDelta(index, deltaDegrees);
        }

        public void MoveToConfiguration(float[] configuration)
        {
            CancelPlan();
            if (configuration == null) return;

            List<float[]> nodes = new List<float[]>(2);
            nodes.Add(_joints.CopyAngles());
            nodes.Add(configuration);
            _path = TimedJointPath.Create(nodes, _chain, MotionSpeedScale);
            _joints.SetTargets(configuration);
        }

        public void GoHome()
        {
            MoveToConfiguration(RobotDefinition.HomePose());
        }

        public void GoStandby()
        {
            MoveToConfiguration(RobotDefinition.StandbyPose());
        }

        public void Stop()
        {
            CancelPlan();
            _joints.SetTargets(_joints.CopyAngles());
        }

        private void CancelPlan()
        {
            _path = null;
        }

        public bool PlanToConfiguration(float[] target, out string message)
        {
            CollisionBox[] activeObstacles = CombinedObstacles();
            if (activeObstacles.Length == 0)
            {
                MoveToConfiguration(target);
                message = "Sin obstáculos registrados: movimiento directo.";
                return true;
            }

            float radius = LinkRadius + PlanningMargin;
            float[] from = _joints.CopyAngles();

            JointSpacePlanner.Result result = JointSpacePlanner.PlanRoute(
                _chain, activeObstacles, radius, radius, _carried, from, target);

            message = result.Message;
            if (!result.Success) return false;

            if (!JointSpacePlanner.PathIsFree(_chain, activeObstacles, radius, radius, _carried,
                                              result.Path, JointSpacePlanner.RouteResolutionDegrees))
            {
                message = "La ruta calculada no es segura: no se ejecuta.";
                return false;
            }

            result.Path[0] = from;

            _path = TimedJointPath.Create(result.Path, _chain, MotionSpeedScale);
            if (_path == null)
            {
                message = "La trayectoria planificada esta vacia.";
                return false;
            }

            _joints.SetTargets(result.Path[result.Path.Count - 1]);
            return true;
        }

        public bool TryGrab(Transform target)
        {
            if (target == null || IsCarrying) return false;

            Vector3 tcp = GetToolWorldPose().UnityPosition;
            if (Vector3.Distance(tcp, target.position) > GrabRadius) return false;

            Vector3 gripPoint = Rig != null && Rig.Tool != null ? Rig.Tool.position : transform.position;
            if (Vector3.Distance(gripPoint, target.position) < 0.06f)
            {
                target.position = gripPoint;
            }

            _heldObject = target;
            target.SetParent(Rig != null ? Rig.Tool : transform, true);
            _carried = ComputeCarriedVolume(target);

            if (Rig != null)
            {
                Rig.FingerClosedOffset = Mathf.Max(0.012f, _carried.HalfExtents.x + 0.013f);
            }

            Rigidbody body = target.GetComponent<Rigidbody>();
            if (body != null)
            {
                body.isKinematic = true;
                body.useGravity = false;
            }

            if (Rig != null) Rig.AlignJawsTo(target.rotation);

            CloseGripper();
            return true;
        }

        public bool ReleaseHeld()
        {
            if (_heldObject == null) return false;

            Transform released = _heldObject;
            _heldObject = null;
            _carried = CarriedVolume.None;
            if (Rig != null) { Rig.FingerClosedOffset = 0.012f; Rig.ResetJaws(); }
            released.SetParent(null, true);

            Rigidbody body = released.GetComponent<Rigidbody>();
            if (body != null)
            {
                body.isKinematic = false;
                body.useGravity = true;
            }

            OpenGripper();
            return true;
        }

        public bool RotateCarried(float deltaDegrees)
        {
            if (_heldObject == null) return false;
            _joints.AddDelta(JointCount - 1, deltaDegrees);
            return true;
        }

        public void OpenGripper()
        {
            _gripperTarget = 1f;
        }

        public void CloseGripper()
        {
            _gripperTarget = 0f;
        }

        public void SetObstacles(CollisionBox[] boxes)
        {
            if (boxes == null)
            {
                Obstacles = new CollisionBox[0];
                return;
            }

            if (Rig == null || Rig.Root == null)
            {
                Obstacles = boxes;
                return;
            }

            Mat4 inverseRotation = Mat4.FromUnityMatrix(
                Matrix4x4.Rotate(Quaternion.Inverse(Rig.Root.rotation)));

            CollisionBox[] local = new CollisionBox[boxes.Length];
            for (int i = 0; i < boxes.Length; i++)
            {
                CollisionBox box = boxes[i];
                box.Center = Vec3.FromUnity(Rig.Root.InverseTransformPoint(box.Center.ToUnity()));
                box.Rotation = inverseRotation * box.Rotation;
                local[i] = box;
            }

            Obstacles = local;
            _combinedDirty = true;
        }

        public void SetDynamicObstacles(CollisionBox[] worldBoxes)
        {
            if (worldBoxes == null || worldBoxes.Length == 0)
            {
                _dynamicBoxes = new CollisionBox[0];
                _combinedDirty = true;
                return;
            }

            if (Rig == null || Rig.Root == null)
            {
                _dynamicBoxes = worldBoxes;
                _combinedDirty = true;
                return;
            }

            Mat4 inverseRotation = Mat4.FromUnityMatrix(
                Matrix4x4.Rotate(Quaternion.Inverse(Rig.Root.rotation)));

            CollisionBox[] local = new CollisionBox[worldBoxes.Length];
            for (int i = 0; i < worldBoxes.Length; i++)
            {
                CollisionBox box = worldBoxes[i];
                box.Center = Vec3.FromUnity(Rig.Root.InverseTransformPoint(box.Center.ToUnity()));
                box.Rotation = inverseRotation * box.Rotation;
                local[i] = box;
            }

            _dynamicBoxes = local;
            _combinedDirty = true;
        }

        private CollisionBox[] CombinedObstacles()
        {
            if (!_combinedDirty) return _combined;

            int staticCount = Obstacles != null ? Obstacles.Length : 0;
            int total = staticCount + _dynamicBoxes.Length;
            if (_combined.Length != total) _combined = new CollisionBox[total];

            for (int i = 0; i < staticCount; i++) _combined[i] = Obstacles[i];
            for (int i = 0; i < _dynamicBoxes.Length; i++) _combined[staticCount + i] = _dynamicBoxes[i];

            _combinedDirty = false;
            return _combined;
        }

        public float VerifyRigConsistency()
        {
            if (Rig == null || _chain == null) return -1f;
            return Rig.VerifyAgainstChain(_chain, _joints.Angles);
        }

        private CarriedVolume ComputeCarriedVolume(Transform crate)
        {
            CarriedVolume volume = CarriedVolume.None;
            if (crate == null || Rig == null || Rig.Tool == null) return volume;

            BoxCollider box = crate.GetComponent<BoxCollider>();
            if (box == null) return volume;

            Transform tool = Rig.Tool;
            Vector3 localCenter = tool.InverseTransformPoint(crate.TransformPoint(box.center));
            Quaternion localRotation = Quaternion.Inverse(tool.rotation) * crate.rotation;
            Vector3 scale = crate.lossyScale;

            volume.Active = true;
            volume.LocalCenter = Vec3.FromUnity(localCenter);
            volume.LocalRotation = Mat4.FromUnityMatrix(Matrix4x4.Rotate(localRotation));
            volume.HalfExtents = Vec3.FromUnity(new Vector3(
                Mathf.Abs(box.size.x * scale.x) * 0.5f,
                Mathf.Abs(box.size.y * scale.y) * 0.5f,
                Mathf.Abs(box.size.z * scale.z) * 0.5f));
            return volume;
        }

        public float MaxJointError(float[] configuration)
        {
            if (configuration == null || _chain == null) return 0f;
            float worst = 0f;
            for (int i = 0; i < _joints.JointCount && i < configuration.Length; i++)
            {
                float d = Mathf.Abs(_joints.Angles[i] - configuration[i]);
                if (d > worst) worst = d;
            }
            return worst;
        }
    }
}

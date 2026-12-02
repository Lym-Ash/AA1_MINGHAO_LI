using AA1.Core;
using AA1.Kinematics;
using AA1.Motion;
using AA1.Robot;
using UnityEngine;

namespace AA1.Game
{

    public class LogisticsGame : MonoBehaviour
    {
        [Header("Referencias")]
        public MyRobotController Controller;
        public Transform CrateTemplate;
        public Transform PickTable;
        public Transform[] Slots = new Transform[0];
        public Collider[] SceneObstacles = new Collider[0];

        [Header("Ajustes")]
        public int TotalCrates = 3;
        public float PlacementSeconds = 0.35f;
        public float PlacementTolerance = 0.22f;

        [Header("Estado (solo lectura)")]
        public int Delivered;
        public int SelectedJoint;
        public string Message = HelpMessage;

        public const string HelpMessage = "W/S girar (1-5 elige eje), J agarrar, K soltar, Z/X girar caja, Q mesa, E paleta, R reiniciar.";

        private float[] _pendingTarget;

        private void ContinueToTarget()
        {
            if (_pendingTarget == null) return;
            if (!Controller.IsIdle) return;

            float[] goal = _pendingTarget;
            _pendingTarget = null;

            string report;
            if (Controller.PlanToConfiguration(goal, out report))
            {
                Message = "Segunda etapa: voy al destino.";
            }
            else
            {
                Message = "Sin ruta segura: " + report;
            }
        }

        private Transform _crate;
        private int _activeSlot;
        private bool _placing;
        private Transform _placingCrate;
        private Vector3 _placeFrom;
        private Vector3 _placeTo;
        private Quaternion _placeFromRot;
        private Quaternion _placeToRot;
        private float _placeT;

        private readonly System.Collections.Generic.List<CollisionBox> _deliveredBoxes = new System.Collections.Generic.List<CollisionBox>();
        private readonly System.Collections.Generic.List<Transform> _pendingCrates = new System.Collections.Generic.List<Transform>();

        public bool IsComplete
        {
            get { return Delivered >= TotalCrates; }
        }

        private void Start()
        {
            if (Controller == null) Controller = FindAnyObjectByType<MyRobotController>();

            if (Controller != null && SceneObstacles != null && SceneObstacles.Length > 0)
            {
                CollisionBox[] boxes = new CollisionBox[SceneObstacles.Length];
                for (int i = 0; i < SceneObstacles.Length; i++)
                {
                    BoxCollider box = SceneObstacles[i] as BoxCollider;
                    if (box != null) boxes[i] = CollisionBox.FromCollider(box);
                }
                Controller.SetObstacles(boxes);
            }

            Delivered = 0;
            _activeSlot = 0;
            SelectedJoint = 1;
            Message = HelpMessage;
            SpawnCrate();
        }

        private void SpawnCrate()
        {
            if (CrateTemplate == null || PickTable == null) return;
            if (_crate != null) Destroy(_crate.gameObject);

            Transform crate = Instantiate(CrateTemplate, CrateTemplate.position, CrateTemplate.rotation);
            crate.gameObject.SetActive(true);
            _crate = crate;
        }

        private void Update()
        {
            UpdatePlacement();
            UpdatePendingObstacles();

            HandleInput();
            ContinueToTarget();
        }

        private void HandleInput()
        {
            if (Input.GetKeyDown(KeyCode.Alpha1)) SelectedJoint = 1;
            if (Input.GetKeyDown(KeyCode.Alpha2)) SelectedJoint = 2;
            if (Input.GetKeyDown(KeyCode.Alpha3)) SelectedJoint = 3;
            if (Input.GetKeyDown(KeyCode.Alpha4)) SelectedJoint = 4;
            if (Input.GetKeyDown(KeyCode.Alpha5)) SelectedJoint = 5;

            float jog = Controller.JogDegreesPerSecond * Time.deltaTime;
            if (Input.GetKey(KeyCode.W)) Controller.JogJoint(SelectedJoint - 1, -jog);
            if (Input.GetKey(KeyCode.S)) Controller.JogJoint(SelectedJoint - 1, jog);

            if (Controller.IsCarrying)
            {
                if (Input.GetKey(KeyCode.Z)) Controller.RotateCarried(-jog);
                if (Input.GetKey(KeyCode.X)) Controller.RotateCarried(jog);
            }

            if (Input.GetKeyDown(KeyCode.J)) TryGrab();
            if (Input.GetKeyDown(KeyCode.K)) TryRelease();
            if (Input.GetKeyDown(KeyCode.Q)) AssistToPick();
            if (Input.GetKeyDown(KeyCode.E)) AssistToDrop();

            if (Input.GetKeyDown(KeyCode.R)) Restart();
        }

        public void TryGrab()
        {
            if (Controller == null || _crate == null || Controller.IsCarrying) return;

            if (Controller.TryGrab(_crate))
            {
                Message = "Caja agarrada. Z/X la giran; E la lleva a la paleta.";
                _crate = null;
            }
            else
            {
                Message = "Demasiado lejos: acerca la pinza a la caja.";
            }
        }

        public void TryRelease()
        {
            if (Controller == null || !Controller.IsCarrying) return;

            Transform held = Controller.HeldObject;
            Vector3 target = Slots.Length > 0 ? Slots[_activeSlot].position : held.position;
            float distance = Vector3.Distance(held.position, target);

            if (distance > PlacementTolerance)
            {
                Message = "Fuera de la ranura (" + distance.ToString("F2") + " m). Acercate mas.";
                return;
            }

            Controller.ReleaseHeld();

            _placingCrate = held;
            _placeFrom = held.position;
            _placeTo = Slots[_activeSlot].position;
            _placeFromRot = held.rotation;
            _placeToRot = Slots[_activeSlot].rotation;
            _placeT = 0f;
            _placing = true;

            Rigidbody body = held.GetComponent<Rigidbody>();
            if (body != null)
            {
                body.isKinematic = true;
                body.useGravity = false;
            }

            Message = "Caja depositada en la ranura " + (_activeSlot + 1) + ".";
        }

        private void UpdatePlacement()
        {
            if (!_placing || _placingCrate == null) return;

            _placeT += Time.deltaTime / Mathf.Max(0.01f, PlacementSeconds);
            float t = MathUtil.SmoothStep(_placeT);
            _placingCrate.position = Vector3.Lerp(_placeFrom, _placeTo, t);
            _placingCrate.rotation = Quaternion.Slerp(_placeFromRot, _placeToRot, t);

            if (_placeT >= 1f)
            {
                _placing = false;
                _placingCrate.SetParent(Slots[_activeSlot], true);
                RegisterDeliveredObstacle(_placingCrate);

                Delivered++;
                _activeSlot++;
                Message = "Entregas: " + Delivered + " / " + TotalCrates;
                if (!IsComplete) SpawnCrate();
                else Message = "Pedido completado. Pulsa R para repetir.";
            }
        }

        private void RegisterDeliveredObstacle(Transform crate)
        {
            if (crate == null) return;
            _pendingCrates.Add(crate);
        }

        private void UpdatePendingObstacles()
        {
            if (_pendingCrates.Count == 0 || Controller == null) return;

            Vector3 tcp = Controller.GetToolWorldPose().UnityPosition;
            bool changed = false;

            for (int i = _pendingCrates.Count - 1; i >= 0; i--)
            {
                Transform crate = _pendingCrates[i];
                if (crate == null) { _pendingCrates.RemoveAt(i); continue; }
                if (Vector3.Distance(tcp, crate.position) < 0.34f) continue;

                BoxCollider box = crate.GetComponent<BoxCollider>();
                if (box != null) _deliveredBoxes.Add(CollisionBox.FromCollider(box));
                _pendingCrates.RemoveAt(i);
                changed = true;
            }

            if (changed) Controller.SetDynamicObstacles(_deliveredBoxes.ToArray());
        }
        public void AssistToPick()
        {
            float[] goal = Stations.PickCopy();
            string report;
            if (Controller.PlanToConfiguration(goal, out report))
            {
                Message = "Ruta segura hacia la mesa de entrada.";
                return;
            }

            if (Controller.PlanToConfiguration(RobotDefinition.StandbyPose(), out report))
            {
                _pendingTarget = goal;
                Message = "Sin ruta directa: repliego el brazo y reintento.";
                return;
            }

            Message = "Sin ruta segura: " + report;
        }

        public void AssistToDrop()
        {
            if (IsComplete) return;

            float[] goal = Stations.DropCopy(_activeSlot);
            string report;
            if (Controller.PlanToConfiguration(goal, out report))
            {
                Message = "Ruta segura hacia la paleta.";
                return;
            }

            if (Controller.PlanToConfiguration(RobotDefinition.StandbyPose(), out report))
            {
                _pendingTarget = goal;
                Message = "Sin ruta directa: repliego el brazo y reintento.";
                return;
            }

            Message = "Sin ruta segura: " + report;
        }

        public void Restart()
        {
            for (int s = 0; s < Slots.Length; s++)
            {
                for (int c = Slots[s].childCount - 1; c >= 0; c--)
                {
                    Destroy(Slots[s].GetChild(c).gameObject);
                }
            }

            if (Controller != null && Controller.IsCarrying)
            {
                Transform held = Controller.HeldObject;
                Controller.ReleaseHeld();
                if (held != null) Destroy(held.gameObject);
            }

            if (_crate != null)
            {
                Destroy(_crate.gameObject);
                _crate = null;
            }

            if (_placing && _placingCrate != null)
            {
                Destroy(_placingCrate.gameObject);
            }

            _deliveredBoxes.Clear();
            _pendingCrates.Clear();
            if (Controller != null) Controller.SetDynamicObstacles(new CollisionBox[0]);

            Delivered = 0;
            _activeSlot = 0;

            _placing = false;
            _placingCrate = null;

            if (Controller != null) Controller.GoHome();
            SpawnCrate();
            Message = "Reiniciado.";
        }

    }
}

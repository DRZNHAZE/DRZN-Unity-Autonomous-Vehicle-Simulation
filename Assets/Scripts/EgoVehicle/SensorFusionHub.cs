using System.Collections.Generic;
using UnityEngine;

namespace DRZN
{
    public struct TrackedVehicleInfo
    {
        public Vector2 position;
        public Vector2 velocity;
        public float headingRad;
        public float radius;
        public float halfLength;
    }

    [DefaultExecutionOrder(0)]
    public class SensorFusionHub : MonoBehaviour
    {
        [Header("Sensör Referansları")]
        public Lidar2DSensor roofLidar;
        public Lidar2DSensor bottomLidar;
        public FrontRadarSensor frontRadar;

        [Header("Ultrasonik Park Sensörleri")]
        public UltrasonicSensor ultraFL;
        public UltrasonicSensor ultraFR;
        public UltrasonicSensor ultraSideL;
        public UltrasonicSensor ultraSideR;
        public UltrasonicSensor ultraRL;
        public UltrasonicSensor ultraRC;
        public UltrasonicSensor ultraRR;

        public Transform rearAxleOrigin;
        public GridMapBuilder gridBuilder;

        [Header("Araç Fiziksel Ölçüleri (Metre)")]
        public float vehicleHalfWidth = 1.0f;
        public float frontBumperOffset = 4.35f;
        public float rearBumperOffset = 1.35f;

        [Header("Dinamik Engel Kümeleme (Yaya / Genel)")]
        public float dynamicClusterRadius = 1.25f;
        public float assumedDynamicRadius = 0.60f;
        public float dynamicCenterDepthOffset = 0.45f;

        public PerceptionSnapshot CurrentState { get; private set; }
        public IReadOnlyList<TrackedVehicleInfo> TrackedVehicles => _currVehicles;

        public float RearMinDistance { get; private set; } = float.PositiveInfinity;
        public bool RearLeftBlocked { get; private set; }
        public bool RearCenterBlocked { get; private set; }
        public bool RearRightBlocked { get; private set; }

        private readonly List<Vector2> _staticPointsBuffer = new List<Vector2>(320);
        private readonly List<Vector2> _pedestrianRawPoints = new List<Vector2>(64);
        private readonly List<TrackedDynamicObstacle> _prevTracked = new List<TrackedDynamicObstacle>(16);
        private readonly List<TrackedDynamicObstacle> _currTracked = new List<TrackedDynamicObstacle>(16);

        private readonly List<TrafficVehicleAgent> _seenVehicleAgents = new List<TrafficVehicleAgent>(12);
        private readonly List<TrackedVehicleInfo> _currVehicles = new List<TrackedVehicleInfo>(12);

        // Collider ID -> TrafficVehicleAgent önbelleği (her karede GetComponentInParent ve OverlapSphere GC tahsisini sıfırlar)
        private readonly Dictionary<int, TrafficVehicleAgent> _colliderVehicleCache = new Dictionary<int, TrafficVehicleAgent>(64);

        private UltrasonicSensor[] _ultrasCache;
        private Vector3 _lastPos;
        private int _dynamicLayerIndex = -1;

        private void Awake()
        {
            _ultrasCache = new[] { ultraFL, ultraFR, ultraSideL, ultraSideR, ultraRL, ultraRC, ultraRR };
            if (gridBuilder == null) gridBuilder = FindFirstObjectByType<GridMapBuilder>();
            _dynamicLayerIndex = LayerMask.NameToLayer("DynamicObstacle");

            if (rearAxleOrigin == null) rearAxleOrigin = transform;
            _lastPos = rearAxleOrigin.position;
            InitializeSnapshot();
        }

        private void Start()
        {
            if (rearAxleOrigin == null) rearAxleOrigin = transform;
            _lastPos = rearAxleOrigin.position;
            InitializeSnapshot();
        }

        private void InitializeSnapshot()
        {
            Vector3 p = rearAxleOrigin.position;
            CurrentState = new PerceptionSnapshot
            {
                position2D = new Vector2(p.x, p.z),
                headingRad = Mathf.Atan2(rearAxleOrigin.forward.z, rearAxleOrigin.forward.x),
                currentSpeed = 0f,
                minObstacleDist = float.PositiveInfinity,
                forwardObstacleDist = float.PositiveInfinity,
                frontTTC = float.PositiveInfinity,
                staticObstaclePoints2D = _staticPointsBuffer,
                dynamicObstacles = _currTracked
            };
        }

        private void FixedUpdate()
        {
            float dt = Time.fixedDeltaTime;
            _staticPointsBuffer.Clear();
            _pedestrianRawPoints.Clear();
            _seenVehicleAgents.Clear();
            _currVehicles.Clear();

            float minBodyClearance = float.PositiveInfinity;
            float minForwardCorridor = float.PositiveInfinity;

            ProcessLidar(roofLidar, ref minBodyClearance, ref minForwardCorridor);
            ProcessLidar(bottomLidar, ref minBodyClearance, ref minForwardCorridor);

            if (frontRadar != null && frontRadar.HasTarget)
            {
                if (frontRadar.TargetDistance < minBodyClearance)
                    minBodyClearance = frontRadar.TargetDistance;
                if (frontRadar.TargetDistance < minForwardCorridor)
                    minForwardCorridor = frontRadar.TargetDistance;
            }

            for (int i = 0; i < _ultrasCache.Length; i++)
            {
                UltrasonicSensor u = _ultrasCache[i];
                if (u == null || !u.HasHit) continue;

                if (u.Distance < minBodyClearance)
                    minBodyClearance = u.Distance;

                Vector2 pt2D = new Vector2(u.HitPoint.x, u.HitPoint.z);
                bool isDynamicHit = (u.HitCollider != null && _dynamicLayerIndex >= 0 && u.HitCollider.gameObject.layer == _dynamicLayerIndex) ||
                                    IsDynamicByMapComparison(u.HitPoint);

                if (isDynamicHit)
                {
                    if (!TryRegisterVehicleFromCollider(u.HitCollider))
                    {
                        Vector2 sensorPos2D = new Vector2(u.transform.position.x, u.transform.position.z);
                        Vector2 rayDir = (pt2D - sensorPos2D).normalized;
                        _pedestrianRawPoints.Add(pt2D + rayDir * dynamicCenterDepthOffset);
                    }
                }
                else
                {
                    _staticPointsBuffer.Add(pt2D);
                }
            }

            BuildTrackedVehiclesList();
            UpdateRearUltrasonicState();
            ClusterAndTrackPedestrians(dt);

            Vector3 currentPos = rearAxleOrigin.position;
            Vector3 disp = currentPos - _lastPos;
            float speed = (dt > 0f && disp.sqrMagnitude < 25f) ? disp.magnitude / dt : 0f;
            _lastPos = currentPos;

            float heading = Mathf.Atan2(rearAxleOrigin.forward.z, rearAxleOrigin.forward.x);

            CurrentState = new PerceptionSnapshot
            {
                position2D = new Vector2(currentPos.x, currentPos.z),
                headingRad = heading,
                currentSpeed = speed,
                minObstacleDist = minBodyClearance,
                forwardObstacleDist = minForwardCorridor,
                frontTTC = frontRadar != null ? frontRadar.TimeToCollision : float.PositiveInfinity,
                leftBlocked = (ultraFL != null && ultraFL.IsTriggered && ultraFL.Distance < 0.75f) ||
                              (ultraSideL != null && ultraSideL.IsTriggered && ultraSideL.Distance < 0.45f),
                rightBlocked = (ultraFR != null && ultraFR.IsTriggered && ultraFR.Distance < 0.75f) ||
                               (ultraSideR != null && ultraSideR.IsTriggered && ultraSideR.Distance < 0.45f),
                staticObstaclePoints2D = _staticPointsBuffer,
                dynamicObstacles = _currTracked
            };
        }

        private bool TryRegisterVehicleFromCollider(Collider col)
        {
            if (col == null) return false;

            int id = col.GetInstanceID();
            if (!_colliderVehicleCache.TryGetValue(id, out TrafficVehicleAgent agent))
            {
                agent = col.GetComponentInParent<TrafficVehicleAgent>();
                _colliderVehicleCache[id] = agent;
            }

            if (agent == null) return false;

            if (!_seenVehicleAgents.Contains(agent))
                _seenVehicleAgents.Add(agent);
            return true;
        }

        private void BuildTrackedVehiclesList()
        {
            for (int i = 0; i < _seenVehicleAgents.Count; i++)
            {
                TrafficVehicleAgent agent = _seenVehicleAgents[i];
                if (agent == null) continue;

                Vector3 pos = agent.transform.position;
                Vector3 fwd = agent.transform.forward;
                Vector2 fwd2D = new Vector2(fwd.x, fwd.z).normalized;

                _currVehicles.Add(new TrackedVehicleInfo
                {
                    position = new Vector2(pos.x, pos.z),
                    velocity = fwd2D * agent.CurrentSpeed,
                    headingRad = Mathf.Atan2(fwd2D.y, fwd2D.x),
                    radius = Mathf.Max(0.95f, agent.vehicleHalfWidth + 0.1f),
                    halfLength = Mathf.Max(1.8f, agent.frontBumperOffset)
                });
            }
        }

        private void UpdateRearUltrasonicState()
        {
            float minRear = float.PositiveInfinity;

            if (ultraRL != null && ultraRL.HasHit && ultraRL.Distance < minRear) minRear = ultraRL.Distance;
            if (ultraRC != null && ultraRC.HasHit && ultraRC.Distance < minRear) minRear = ultraRC.Distance;
            if (ultraRR != null && ultraRR.HasHit && ultraRR.Distance < minRear) minRear = ultraRR.Distance;

            RearMinDistance = minRear;
            RearLeftBlocked = ultraRL != null && ultraRL.IsTriggered && ultraRL.Distance < 0.85f;
            RearCenterBlocked = ultraRC != null && ultraRC.IsTriggered && ultraRC.Distance < 0.75f;
            RearRightBlocked = ultraRR != null && ultraRR.IsTriggered && ultraRR.Distance < 0.85f;
        }

        private bool IsDynamicByMapComparison(Vector3 worldPoint)
        {
            if (gridBuilder == null) return false;
            if (gridBuilder.ObstacleDistMeters != null)
                return gridBuilder.SampleObstacleDistance(worldPoint.x, worldPoint.z) > gridBuilder.cellSize * 1.6f;

            if (gridBuilder.CellStates == null) return false;
            Vector2Int g = gridBuilder.WorldToGrid(worldPoint);
            int w = gridBuilder.Width;
            int h = gridBuilder.Height;
            if (g.x < 1 || g.x >= w - 1 || g.y < 1 || g.y >= h - 1) return false;

            for (int dx = -1; dx <= 1; dx++)
            {
                int col = (g.x + dx) * h;
                for (int dy = -1; dy <= 1; dy++)
                {
                    if (gridBuilder.CellStates[col + g.y + dy] == 1)
                        return false;
                }
            }
            return true;
        }

        private void ProcessLidar(Lidar2DSensor lidar, ref float minBodyClearance, ref float minForwardCorridor)
        {
            if (lidar == null || lidar.Hits == null) return;

            Vector2 sensorPos2D = new Vector2(lidar.transform.position.x, lidar.transform.position.z);

            for (int i = 0; i < lidar.Hits.Length; i++)
            {
                LidarRayHit h = lidar.Hits[i];
                if (!h.hit) continue;

                Vector2 pt2D = new Vector2(h.worldPoint.x, h.worldPoint.z);
                bool isDynamicHit = h.isDynamic || IsDynamicByMapComparison(h.worldPoint);

                if (isDynamicHit)
                {
                    if (!TryRegisterVehicleFromCollider(h.collider))
                    {
                        Vector2 rayDir = (pt2D - sensorPos2D).normalized;
                        _pedestrianRawPoints.Add(pt2D + rayDir * dynamicCenterDepthOffset);
                    }
                }
                else
                {
                    _staticPointsBuffer.Add(pt2D);
                }

                Vector3 localPt = rearAxleOrigin.InverseTransformPoint(h.worldPoint);

                float dx = Mathf.Max(0f, Mathf.Abs(localPt.x) - vehicleHalfWidth);
                float dz = 0f;
                if (localPt.z > frontBumperOffset) dz = localPt.z - frontBumperOffset;
                else if (localPt.z < -rearBumperOffset) dz = -rearBumperOffset - localPt.z;

                float bodyDist = Mathf.Sqrt(dx * dx + dz * dz);
                if (bodyDist < minBodyClearance)
                    minBodyClearance = bodyDist;

                if (localPt.z > frontBumperOffset * 0.4f && Mathf.Abs(localPt.x) <= vehicleHalfWidth + 0.25f)
                {
                    float forwardDist = Mathf.Max(0f, localPt.z - frontBumperOffset);
                    if (forwardDist < minForwardCorridor)
                        minForwardCorridor = forwardDist;
                }
            }
        }

        private void ClusterAndTrackPedestrians(float dt)
        {
            _prevTracked.Clear();
            _prevTracked.AddRange(_currTracked);
            _currTracked.Clear();

            if (_pedestrianRawPoints.Count == 0) return;

            float clusterSq = dynamicClusterRadius * dynamicClusterRadius;
            for (int i = 0; i < _pedestrianRawPoints.Count; i++)
            {
                Vector2 pt = _pedestrianRawPoints[i];
                bool merged = false;

                for (int c = 0; c < _currTracked.Count; c++)
                {
                    TrackedDynamicObstacle existing = _currTracked[c];
                    if ((existing.position - pt).sqrMagnitude <= clusterSq)
                    {
                        existing.position = Vector2.Lerp(existing.position, pt, 0.35f);
                        _currTracked[c] = existing;
                        merged = true;
                        break;
                    }
                }

                if (!merged)
                {
                    _currTracked.Add(new TrackedDynamicObstacle
                    {
                        position = pt,
                        velocity = Vector2.zero,
                        radius = assumedDynamicRadius
                    });
                }
            }

            if (dt <= 0.0001f) return;

            for (int c = 0; c < _currTracked.Count; c++)
            {
                TrackedDynamicObstacle curr = _currTracked[c];
                float bestDistSq = 4.0f;
                Vector2 estimatedVel = Vector2.zero;

                for (int p = 0; p < _prevTracked.Count; p++)
                {
                    float dSq = (curr.position - _prevTracked[p].position).sqrMagnitude;
                    if (dSq < bestDistSq)
                    {
                        bestDistSq = dSq;
                        Vector2 rawVel = (curr.position - _prevTracked[p].position) / dt;
                        rawVel = Vector2.ClampMagnitude(rawVel, 12f);
                        estimatedVel = Vector2.Lerp(_prevTracked[p].velocity, rawVel, 0.45f);
                    }
                }

                curr.velocity = estimatedVel;
                _currTracked[c] = curr;
            }
        }
    }
}

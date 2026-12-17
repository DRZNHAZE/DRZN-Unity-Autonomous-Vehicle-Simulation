using System.Collections.Generic;
using UnityEngine;

namespace DRZN
{
    [DefaultExecutionOrder(-100)]
    [RequireComponent(typeof(Rigidbody))]
    public class TrafficVehicleAgent : MonoBehaviour
    {
        public static readonly List<TrafficVehicleAgent> All = new List<TrafficVehicleAgent>();

        [Header("Rota ve Hareket")]
        public TrafficWaypointNode currentTargetNode;
        public float maxSpeed = 8.5f;
        public float accel = 6.5f;
        public float brakeDecel = 12.0f;
        public float turnSpeed = 6.5f;
        public float nodeReachRadius = 2.2f;
        public float maxYieldWait = 4.5f;

        [Header("Takip Mesafesi & Engel Algılama")]
        public float frontSensorLength = 10.5f;
        public float safeFollowDistance = 3.8f;
        public float vehicleHalfWidth = 0.85f;
        public float frontBumperOffset = 2.1f;
        public LayerMask obstacleMask;

        public float CurrentSpeed { get; private set; }
        public float UpcomingTurnDeg { get; private set; }

        private Rigidbody _rb;
        private Transform _rootTransform;
        private int _dynamicLayer = -1;
        private int _egoLayer = -1;
        private readonly RaycastHit[] _hitBuffer = new RaycastHit[16];
        private readonly Dictionary<int, TrafficVehicleAgent> _colliderAgentCache = new Dictionary<int, TrafficVehicleAgent>(32);
        private readonly Dictionary<int, bool> _colliderEgoCache = new Dictionary<int, bool>(16);
        private readonly Dictionary<int, float> _zoneWaitTimers = new Dictionary<int, float>(8);

        private Vector3 _prevPoint;
        private TrafficWaypointNode _nextNode;
        private float _speedFactor = 1f;
        private float _stoppedStandoffTimer;
        private Vector3 _debugLookahead;

        private AutonomousDriver _egoDriver;
        private VehicleKinematics _egoKinematics;
        private Transform _egoTransform;

        private void OnEnable()
        {
            if (!All.Contains(this))
                All.Add(this);
        }

        private void OnDisable()
        {
            All.Remove(this);
        }

        private void Awake()
        {
            _rb = GetComponent<Rigidbody>();
            _rb.isKinematic = true;
            _rb.interpolation = RigidbodyInterpolation.Interpolate;
            _rootTransform = transform.root;

            _dynamicLayer = LayerMask.NameToLayer("DynamicObstacle");
            _egoLayer = LayerMask.NameToLayer("EgoVehicle");

            if (_dynamicLayer >= 0)
                SetLayerRecursively(gameObject, _dynamicLayer);

            if (obstacleMask.value == 0)
                obstacleMask = ~LayerMask.GetMask("Ground", "Ignore Raycast");

            System.Random rng = new System.Random(GetInstanceID());
            _speedFactor = 0.85f + (float)rng.NextDouble() * 0.25f;

            _egoDriver = FindFirstObjectByType<AutonomousDriver>();
            if (_egoDriver != null)
            {
                _egoTransform = _egoDriver.transform;
                _egoKinematics = _egoDriver.kinematics != null
                    ? _egoDriver.kinematics
                    : _egoDriver.GetComponent<VehicleKinematics>();
            }
        }

        private void Start()
        {
            _prevPoint = transform.position - transform.forward * 2f;
            _nextNode = currentTargetNode != null ? currentTargetNode.GetNextNode() : null;
        }

        private void FixedUpdate()
        {
            float dt = Time.fixedDeltaTime;
            if (currentTargetNode == null)
            {
                CurrentSpeed = Mathf.MoveTowards(CurrentSpeed, 0f, brakeDecel * dt);
                if (CurrentSpeed > 0.01f)
                {
                    Vector3 fwdIdle = _rb.rotation * Vector3.forward;
                    _rb.MovePosition(_rb.position + fwdIdle * (CurrentSpeed * dt));
                }
                return;
            }

            Vector3 myPos = _rb.position;
            Vector3 myFwd = _rb.rotation * Vector3.forward;

            Vector3 targetPos = currentTargetNode.transform.position;
            targetPos.y = myPos.y;
            Vector3 prevPt = new Vector3(_prevPoint.x, myPos.y, _prevPoint.z);

            Vector3 segToCurr = targetPos - prevPt;
            float distToNode = Vector3.Distance(myPos, targetPos);
            Vector3 segDir = segToCurr.sqrMagnitude > 0.001f ? segToCurr.normalized : myFwd;

            bool passedNode = Vector3.Dot(myPos - targetPos, segDir) > 0f;
            if (distToNode < nodeReachRadius || passedNode)
            {
                _prevPoint = targetPos;
                prevPt = targetPos;
                currentTargetNode = _nextNode;
                _nextNode = currentTargetNode != null ? currentTargetNode.GetNextNode() : null;

                if (currentTargetNode == null)
                {
                    CurrentSpeed = Mathf.MoveTowards(CurrentSpeed, 0f, brakeDecel * dt);
                    if (CurrentSpeed > 0.01f)
                        _rb.MovePosition(myPos + myFwd * (CurrentSpeed * dt));
                    return;
                }

                targetPos = currentTargetNode.transform.position;
                targetPos.y = myPos.y;
                segToCurr = targetPos - prevPt;
                distToNode = Vector3.Distance(myPos, targetPos);
                segDir = segToCurr.sqrMagnitude > 0.001f ? segToCurr.normalized : myFwd;
            }

            // Viraj açısı ve hız limiti hesaplama
            float turnAngle = 0f;
            UpcomingTurnDeg = 0f;
            Vector3 nextPos = targetPos;
            if (_nextNode != null)
            {
                nextPos = _nextNode.transform.position;
                nextPos.y = myPos.y;
                Vector3 nextSeg = nextPos - targetPos;
                if (nextSeg.sqrMagnitude > 0.001f && segToCurr.sqrMagnitude > 0.001f)
                {
                    Vector3 d1 = segToCurr.normalized;
                    Vector3 d2 = nextSeg.normalized;
                    turnAngle = Vector3.Angle(d1, d2);
                    UpcomingTurnDeg = Vector3.SignedAngle(d1, d2, Vector3.up);
                }
            }

            float personalMax = maxSpeed * _speedFactor;
            float vCorner = Mathf.Lerp(personalMax, 3.2f, Mathf.Clamp01(turnAngle / 90f));
            float vAllow = Mathf.Sqrt(vCorner * vCorner + 2f * 3.0f * distToNode);
            float desiredSpeed = Mathf.Min(personalMax, Mathf.Min(currentTargetNode.segmentSpeedLimit, vAllow));

            // Ön araç/engel takibi
            float leadDist = ScanFrontObstacle(myPos, myFwd, _rb.rotation, out float leadSpeed, out TrafficVehicleAgent blockingAgent);
            float followGap = safeFollowDistance + CurrentSpeed * 1.2f;
            if (leadDist < safeFollowDistance)
            {
                desiredSpeed = 0f;
            }
            else if (leadDist < frontSensorLength)
            {
                float followDesired = Mathf.Max(0f, leadSpeed + (leadDist - followGap) * 0.8f);
                desiredSpeed = Mathf.Min(desiredSpeed, followDesired);
            }

            // Kavşak yol verme (Intersection Yielding)
            desiredSpeed = ApplyIntersectionYielding(myPos, myFwd, desiredSpeed, dt);

            // Kavşak içi çapraz/karşılıklı duraklama (standoff) çözücü
            if (CurrentSpeed < 0.2f && desiredSpeed < 0.2f)
                _stoppedStandoffTimer += dt;
            else
                _stoppedStandoffTimer = 0f;

            if (_stoppedStandoffTimer > 3.0f && blockingAgent != null && blockingAgent.CurrentSpeed < 0.2f)
            {
                float fwdDot = Vector3.Dot(myFwd, blockingAgent.transform.forward);
                if (fwdDot < 0.45f && leadDist > 1.3f && GetInstanceID() < blockingAgent.GetInstanceID())
                    desiredSpeed = Mathf.Max(desiredSpeed, 2.5f);
            }

            float rate = desiredSpeed < CurrentSpeed ? brakeDecel : accel;
            CurrentSpeed = Mathf.MoveTowards(CurrentSpeed, desiredSpeed, rate * dt);

            // Saf takip (Pure Pursuit) direksiyon kontrolü
            float lookaheadL = Mathf.Clamp(2.5f + 0.45f * CurrentSpeed, 3f, 7f);
            Vector3 lookPt = ComputePolylineLookahead(myPos, prevPt, targetPos, _nextNode != null ? nextPos : (Vector3?)null, lookaheadL);
            _debugLookahead = lookPt;

            Quaternion nextRot = _rb.rotation;
            if (CurrentSpeed > 0.05f)
            {
                Vector3 toLook = lookPt - myPos;
                toLook.y = 0f;
                if (toLook.sqrMagnitude > 0.001f)
                {
                    float alphaDeg = Vector3.SignedAngle(myFwd, toLook.normalized, Vector3.up);
                    float maxYawDegPerSec = (CurrentSpeed * Mathf.Tan(38f * Mathf.Deg2Rad) / 2.6f) * Mathf.Rad2Deg;
                    float yawDegPerSec = Mathf.Clamp(
                        (CurrentSpeed * 2f * Mathf.Sin(alphaDeg * Mathf.Deg2Rad) / lookaheadL) * Mathf.Rad2Deg,
                        -maxYawDegPerSec,
                        maxYawDegPerSec);

                    nextRot = _rb.rotation * Quaternion.Euler(0f, yawDegPerSec * dt, 0f);
                    _rb.MoveRotation(nextRot);
                }
            }

            Vector3 nextFwd = nextRot * Vector3.forward;
            _rb.MovePosition(myPos + nextFwd * (CurrentSpeed * dt));
        }

        private static Vector3 ComputePolylineLookahead(
            Vector3 pos, Vector3 prevPt, Vector3 currPt, Vector3? nextPt, float lookaheadDist)
        {
            Vector3 ab = currPt - prevPt;
            float abLenSq = ab.sqrMagnitude;
            float t = abLenSq > 0.0001f ? Mathf.Clamp01(Vector3.Dot(pos - prevPt, ab) / abLenSq) : 1f;
            Vector3 proj = prevPt + ab * t;

            float remOnCurr = Vector3.Distance(proj, currPt);
            if (remOnCurr >= lookaheadDist || !nextPt.HasValue)
                return remOnCurr > 0.01f ? Vector3.MoveTowards(proj, currPt, lookaheadDist) : currPt;

            float leftover = lookaheadDist - remOnCurr;
            return Vector3.MoveTowards(currPt, nextPt.Value, leftover);
        }

        private float ApplyIntersectionYielding(Vector3 myPos, Vector3 myFwd, float desiredSpeed, float dt)
        {
            var zones = TrafficIntersectionZone.All;
            if (zones == null || zones.Count == 0) return desiredSpeed;

            for (int z = 0; z < zones.Count; z++)
            {
                TrafficIntersectionZone zone = zones[z];
                if (zone == null) continue;

                int zid = zone.GetInstanceID();
                Vector3 zc = zone.Center;
                zc.y = myPos.y;

                Vector3 toZone = zc - myPos;
                float dist = toZone.magnitude;

                if (dist < zone.radius || dist > zone.radius + 9f)
                {
                    _zoneWaitTimers[zid] = 0f;
                    continue;
                }

                Vector3 toZoneNorm = dist > 0.001f ? toZone / dist : myFwd;
                if (Vector3.Dot(myFwd, toZoneNorm) < 0.5f)
                {
                    _zoneWaitTimers[zid] = 0f;
                    continue;
                }

                float myEta = (dist - zone.radius) / Mathf.Max(2.0f, CurrentSpeed);
                bool hasConflict = false;
                bool zoneOccupied = false;

                for (int i = 0; i < All.Count; i++)
                {
                    TrafficVehicleAgent other = All[i];
                    if (other == null || other == this) continue;

                    Vector3 op = other.transform.position;
                    op.y = myPos.y;
                    Vector3 ofwd = other.transform.forward;
                    ofwd.y = 0f;
                    if (ofwd.sqrMagnitude > 0.001f) ofwd.Normalize();

                    float fwdDot = Vector3.Dot(ofwd, myFwd);
                    if (fwdDot > 0.85f && Vector3.Dot(op - myPos, myFwd) > 0f)
                        continue;

                    if (fwdDot < -0.85f && Mathf.Abs(UpcomingTurnDeg) < 30f && Mathf.Abs(other.UpcomingTurnDeg) < 30f)
                        continue;

                    float od = Vector3.Distance(op, zc);
                    if (od < zone.radius)
                    {
                        // Diğer araç zaten durmuşsa ve bizim önceliğimiz varsa kilitlenmeyi önle
                        if (other.CurrentSpeed < 0.25f && GetInstanceID() < other.GetInstanceID())
                            continue;

                        hasConflict = true;
                        if (other.CurrentSpeed >= 0.4f)
                            zoneOccupied = true;
                        break;
                    }

                    if (od < zone.radius + 9f && other.CurrentSpeed > 0.5f)
                    {
                        Vector3 oToZ = (zc - op).normalized;
                        if (Vector3.Dot(ofwd, oToZ) > 0.5f)
                        {
                            float oEta = (od - zone.radius) / Mathf.Max(2.0f, other.CurrentSpeed);
                            if (oEta < myEta - 0.3f || (Mathf.Abs(oEta - myEta) <= 0.3f && other.GetInstanceID() < GetInstanceID()))
                                hasConflict = true;
                        }
                    }
                }

                if (!zoneOccupied && _egoTransform != null)
                {
                    Vector3 ep = _egoTransform.position;
                    ep.y = myPos.y;
                    float ed = Vector3.Distance(ep, zc);
                    if (ed < zone.radius + 1f)
                    {
                        hasConflict = true;
                        if (_egoKinematics == null || Mathf.Abs(_egoKinematics.CurrentLinearVelocity) >= 0.35f)
                            zoneOccupied = true;
                    }
                    else if (ed < zone.radius + 9f && _egoKinematics != null && Mathf.Abs(_egoKinematics.CurrentLinearVelocity) > 1f)
                    {
                        Vector3 efwd = _egoTransform.forward;
                        efwd.y = 0f;
                        if (efwd.sqrMagnitude > 0.001f) efwd.Normalize();

                        if (Vector3.Dot(efwd, (zc - ep).normalized) > 0.5f)
                        {
                            float eEta = (ed - zone.radius) / Mathf.Max(2.0f, Mathf.Abs(_egoKinematics.CurrentLinearVelocity));
                            if (eEta < myEta - 0.3f)
                                hasConflict = true;
                        }
                    }
                }

                if (hasConflict)
                {
                    _zoneWaitTimers.TryGetValue(zid, out float waited);
                    waited += dt;
                    _zoneWaitTimers[zid] = waited;

                    if (waited >= maxYieldWait && !zoneOccupied)
                        continue;

                    float stopCap = Mathf.Sqrt(2f * 4f * Mathf.Max(0f, dist - zone.radius - 1f));
                    desiredSpeed = Mathf.Min(desiredSpeed, stopCap);
                }
                else
                {
                    _zoneWaitTimers[zid] = 0f;
                }
            }

            return desiredSpeed;
        }

        private float ScanFrontObstacle(Vector3 myPos, Vector3 myFwd, Quaternion myRot, out float leadSpeed, out TrafficVehicleAgent blockingAgent)
        {
            leadSpeed = 0f;
            blockingAgent = null;
            Vector3 origin = myPos + Vector3.up * 0.95f + myFwd * frontBumperOffset;
            Vector3 halfExtents = new Vector3(vehicleHalfWidth * 0.58f, 0.35f, 0.2f);

            int hitCount = Physics.BoxCastNonAlloc(
                origin, halfExtents, myFwd, _hitBuffer, myRot, frontSensorLength, obstacleMask, QueryTriggerInteraction.Ignore);

            float closest = float.PositiveInfinity;
            for (int i = 0; i < hitCount; i++)
            {
                Collider col = _hitBuffer[i].collider;
                if (col == null || col.transform.root == _rootTransform)
                    continue;

                int cid = col.GetInstanceID();
                if (!_colliderAgentCache.TryGetValue(cid, out TrafficVehicleAgent otherAgent))
                {
                    otherAgent = col.GetComponentInParent<TrafficVehicleAgent>();
                    _colliderAgentCache[cid] = otherAgent;
                }

                if (!_colliderEgoCache.TryGetValue(cid, out bool isEgo))
                {
                    isEgo = (col.gameObject.layer == _egoLayer) || (col.GetComponentInParent<AutonomousDriver>() != null);
                    _colliderEgoCache[cid] = isEgo;
                }

                int hitLayer = col.gameObject.layer;
                if (otherAgent == null && !isEgo && hitLayer != _dynamicLayer)
                    continue;

                if (_hitBuffer[i].distance < closest)
                {
                    closest = _hitBuffer[i].distance;
                    blockingAgent = otherAgent;
                    if (otherAgent != null)
                        leadSpeed = otherAgent.CurrentSpeed;
                    else if (isEgo && _egoKinematics != null)
                        leadSpeed = Mathf.Abs(_egoKinematics.CurrentLinearVelocity);
                    else
                        leadSpeed = 0f;
                }
            }
            return closest;
        }

        private static void SetLayerRecursively(GameObject obj, int layer)
        {
            obj.layer = layer;
            foreach (Transform child in obj.transform)
                SetLayerRecursively(child.gameObject, layer);
        }

        private void OnDrawGizmosSelected()
        {
            Gizmos.color = new Color(1f, 0.3f, 0.2f, 0.45f);
            Vector3 start = transform.position + Vector3.up * 0.95f + transform.forward * frontBumperOffset;
            Gizmos.DrawLine(start, start + transform.forward * frontSensorLength);

            if (_debugLookahead.sqrMagnitude > 0.01f)
            {
                Gizmos.color = Color.cyan;
                Gizmos.DrawWireSphere(_debugLookahead, 0.45f);
            }
        }
    }
}

using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;

namespace DRZN
{
    [DefaultExecutionOrder(50)]
    public class AutonomousDriver : MonoBehaviour
    {
        [Header("Sistem Referansları")]
        public GridMapBuilder gridBuilder;
        public SensorFusionHub sensorHub;
        public VehicleKinematics kinematics;
        public LineRenderer pathRenderer;
        public RouteRecoveryController routeRecovery;

        [Header("Aktif Planlayıcı ve P1 Karşılaştırma Modu")]
        public PlannerAlgorithmMode activePlannerMode = PlannerAlgorithmMode.HybridAStar;
        public bool runP1AlgorithmBenchmarkOnPlan = true;
        public GridConnectivity p1GridConnectivity = GridConnectivity.EightWay;

        [Header("Dinamik İleri Bakış (Lookahead)")]
        public float minLookahead = 7.5f;
        public float maxLookahead = 17.0f;

        [Header("İntegral Viraj Erken Frenleme")]
        public float turnScanHorizon = 34.0f;
        public float sharpCornerThresholdDeg = 32f;
        public float cornerEntrySpeed = 5.8f;
        public float smoothBrakeDecel = 2.4f;

        [Header("Kurtarma ve Yeniden Planlama")]
        public float reverseTriggerSeconds = 1.35f;
        public float stuckWindowSeconds = 4.5f;
        public float minNetDisplacementMeters = 0.85f;
        public float replanCooldownSeconds = 2.8f;

        [Header("Görsel Rota Çizgisi")]
        public bool trimPassedPathLine = true;
        public bool showPathLine = true;

        private readonly HybridAStarPlanner _hybridAstar = new HybridAStarPlanner();
        private readonly GridSearchPlanner _gridSearchPlanner = new GridSearchPlanner();
        private readonly DynamicWindowPlanner _dwa = new DynamicWindowPlanner();

        private readonly List<PathWaypoint> _waypoints = new List<PathWaypoint>(128);
        private int _currentWaypointIndex;
        private bool _hasActiveMission;
        private bool _isPlanningAsync;
        private Vector3 _activeGoalWorld;
        private CancellationTokenSource _planCts;
        private Task _activeP1BenchmarkTask;

        public HybridPathPlanResult LastPlanResult { get; private set; }
        public VelocityCommand LastCommand { get; private set; }
        public MissionMetrics CurrentMetrics { get; private set; } = new MissionMetrics();
        public bool IsBlockedStuck { get; private set; }
        public bool HasActiveMission => _hasActiveMission;
        public bool IsPlanning => _isPlanningAsync;
        public int CurrentWaypointIndex => _currentWaypointIndex;
        public int TotalWaypoints => _waypoints.Count;
        public Vector3 ActiveGoalWorld => _activeGoalWorld;
        public float RemainingRouteMeters { get; private set; }
        public LaneCellType CurrentLaneType { get; private set; } = LaneCellType.Free;
        public float CurrentLaneHeadingErrDeg { get; private set; }

        private Vector2 _windowStartPos;
        private Vector2 _lastMetricPos;
        private Vector2 _lastStuckPos;
        private float _windowTimer;
        private float _reverseTriggeredInWindowAt;
        private float _replanCooldownTimer;
        private float _cuspDwellTimer;
        private int _stuckReplanCount;
        private bool _stuckAborted;
        private bool _wasRecovering;
        private bool _wasEmergencyStopped;
        private bool _wasReverseLeg;
        private bool _wasWaitingTraffic;
        private float _smoothedApproachCap = 8.33f;

        // Kinematik Rigidbody çarpışma tespiti için sıfır-tahsisli (non-alloc) tamponlar
        private BoxCollider _bodyCollider;
        private LayerMask _collisionCheckMask;
        private readonly Collider[] _overlapBuffer = new Collider[12];
        private readonly Dictionary<int, float> _recentCollisionTimestamps = new Dictionary<int, float>(16);

        private void Awake()
        {
            if (routeRecovery == null)
                routeRecovery = GetComponent<RouteRecoveryController>();
            if (kinematics == null)
                kinematics = GetComponent<VehicleKinematics>();
            if (sensorHub == null)
                sensorHub = GetComponent<SensorFusionHub>();
            if (gridBuilder == null)
                gridBuilder = FindFirstObjectByType<GridMapBuilder>();

            _bodyCollider = GetComponent<BoxCollider>();
            _collisionCheckMask = LayerMask.GetMask("StaticObstacle", "DynamicObstacle");
            _lastMetricPos = new Vector2(transform.position.x, transform.position.z);
        }

        private void Start()
        {
            if (gridBuilder != null && gridBuilder.WalkableFlat != null)
            {
                PlannerMapSnapshot snap = PlannerMapSnapshot.FromBuilder(gridBuilder);
                _hybridAstar.WarmupBuffers(snap);
            }
        }

        private void OnDestroy()
        {
            _planCts?.Cancel();
            _planCts?.Dispose();
        }

        public void ResetMetrics(string scenarioName, int seed)
        {
            CurrentMetrics = new MissionMetrics
            {
                scenarioName = scenarioName,
                randomSeed = seed,
                minClearanceObserved = float.PositiveInfinity
            };
            _recentCollisionTimestamps.Clear();
            Transform origin = GetOriginTransform();
            _lastMetricPos = new Vector2(origin.position.x, origin.position.z);
        }

        public void CancelMission()
        {
            _planCts?.Cancel();
            _isPlanningAsync = false;
            _hasActiveMission = false;
            _stuckAborted = false;
            _cuspDwellTimer = 0f;
            _waypoints.Clear();
            _currentWaypointIndex = 0;
            RemainingRouteMeters = 0f;
            _dwa.ResetState();
            routeRecovery?.ResetTimers();
            if (pathRenderer != null)
                pathRenderer.positionCount = 0;

            LastCommand = new VelocityCommand
            {
                linearV = 0f,
                angularW = 0f,
                emergencyStop = false,
                missionState = MissionState.Idle,
                stateReason = "GÖREV İPTAL EDİLDİ"
            };
        }

        public void TriggerManualReplan()
        {
            if (_isPlanningAsync) return;
            if (_hasActiveMission || _activeGoalWorld.sqrMagnitude > 0.01f)
            {
                _replanCooldownTimer = 0f;
                _stuckReplanCount = 0;
                ReplanInternal(false);
            }
        }

        public void SetPathLineVisible(bool visible)
        {
            showPathLine = visible;
            if (pathRenderer != null)
                pathRenderer.enabled = visible;
        }

        private Transform GetOriginTransform()
        {
            return sensorHub != null && sensorHub.rearAxleOrigin != null
                ? sensorHub.rearAxleOrigin
                : transform;
        }

        public async void SetDestination(Vector3 targetWorldPos)
        {
            await SetDestinationAsync(targetWorldPos);
        }

        public Task<bool> SetDestinationAsync(Vector3 targetWorldPos)
        {
            _stuckReplanCount = 0;
            _stuckAborted = false;
            return SetDestinationInternalAsync(targetWorldPos, false);
        }

        private async void ReplanInternal(bool forceRelaxed)
        {
            await SetDestinationInternalAsync(_activeGoalWorld, forceRelaxed);
        }

        private async Task<bool> SetDestinationInternalAsync(Vector3 targetWorldPos, bool forceRelaxed)
        {
            if (gridBuilder == null) return false;

            if (!forceRelaxed && gridBuilder.TrySnapToLaneCenter(targetWorldPos, 10f, out Vector3 laneCenteredGoal))
                targetWorldPos = laneCenteredGoal;

            _planCts?.Cancel();
            _planCts?.Dispose();
            _planCts = new CancellationTokenSource();
            CancellationToken token = _planCts.Token;

            _activeGoalWorld = targetWorldPos;
            _isPlanningAsync = true;
            _stuckAborted = false;

            Transform origin = GetOriginTransform();
            Vector3 startPos = origin.position;
            float currentHeadingRad = Mathf.Atan2(origin.forward.z, origin.forward.x);

            PlannerMapSnapshot mapSnapshot = PlannerMapSnapshot.FromBuilder(gridBuilder);
            bool startInBounds = gridBuilder.TryWorldToGrid(startPos, out Vector2Int sGrid);
            bool goalInBounds = gridBuilder.TryWorldToGrid(targetWorldPos, out Vector2Int gGrid);
            if (!startInBounds) sGrid = new Vector2Int(-1, -1);
            if (!goalInBounds) gGrid = new Vector2Int(-1, -1);

            bool runP1 = runP1AlgorithmBenchmarkOnPlan;
            GridConnectivity conn = p1GridConnectivity;
            PlannerAlgorithmMode chosenMode = activePlannerMode;

            HybridPathPlanResult result;

            if (chosenMode == PlannerAlgorithmMode.HybridAStar)
            {
                result = await _hybridAstar.FindPathAsync(mapSnapshot, startPos, currentHeadingRad, targetWorldPos, forceRelaxed, token);
            }
            else
            {
                bool useHeur = chosenMode == PlannerAlgorithmMode.GridAStar;
                result = await Task.Run(() =>
                {
                    var entry = _gridSearchPlanner.SolveGrid(
                        mapSnapshot.walkableFlat, mapSnapshot.width, mapSnapshot.height,
                        mapSnapshot.worldOrigin, mapSnapshot.cellSize,
                        sGrid, gGrid, useHeur, conn,
                        out List<PathWaypoint> gridWps, buildWaypoints: true, smoothPath: true, token: token);

                    return new HybridPathPlanResult
                    {
                        success = entry.success,
                        waypoints = gridWps,
                        pathLengthMeters = entry.pathLengthMeters,
                        expandedNodes = entry.expandedNodes,
                        computationTimeMs = entry.computationTimeMs,
                        statusMessage = $"{entry.algorithmName}: {entry.note}"
                    };
                }, token);
            }

            if (token.IsCancellationRequested)
                return false;

            _isPlanningAsync = false;
            LastPlanResult = result;
            CurrentMetrics.lastPlanTimeMs = result.computationTimeMs;
            CurrentMetrics.lastExpandedNodes = result.expandedNodes;

            if (runP1)
            {
                _activeP1BenchmarkTask = Task.Run(() =>
                {
                    if (token.IsCancellationRequested) return;

                    var dijkstraEntry = _gridSearchPlanner.SolveGrid(
                        mapSnapshot.walkableFlat, mapSnapshot.width, mapSnapshot.height,
                        mapSnapshot.worldOrigin, mapSnapshot.cellSize,
                        sGrid, gGrid, false, conn, out _, false, false, token);

                    if (token.IsCancellationRequested) return;

                    var astarEntry = _gridSearchPlanner.SolveGrid(
                        mapSnapshot.walkableFlat, mapSnapshot.width, mapSnapshot.height,
                        mapSnapshot.worldOrigin, mapSnapshot.cellSize,
                        sGrid, gGrid, true, conn, out _, false, false, token);

                    HybridPathPlanResult hybridBenchResult = chosenMode == PlannerAlgorithmMode.HybridAStar
                        ? result
                        : _hybridAstar.FindPathSync(mapSnapshot, startPos, currentHeadingRad, targetWorldPos);

                    var hybridEntry = new AlgorithmBenchmarkEntry
                    {
                        algorithmName = "Hibrit A* (Kinematik)",
                        success = hybridBenchResult.success,
                        pathLengthMeters = hybridBenchResult.pathLengthMeters,
                        pathCost = hybridBenchResult.pathLengthMeters,
                        expandedNodes = hybridBenchResult.expandedNodes,
                        computationTimeMs = hybridBenchResult.computationTimeMs,
                        note = hybridBenchResult.statusMessage
                    };

                    if (!token.IsCancellationRequested)
                        result.p1Comparisons = new List<AlgorithmBenchmarkEntry> { dijkstraEntry, astarEntry, hybridEntry };
                }, token);
            }

            _waypoints.Clear();

            if (!result.success || result.waypoints == null || result.waypoints.Count == 0)
            {
                _hasActiveMission = false;
                RemainingRouteMeters = 0f;
                CurrentMetrics.completed = true;
                CurrentMetrics.goalReached = false;
                if (pathRenderer != null) pathRenderer.positionCount = 0;
                Debug.LogWarning($"[Planlayıcı] {result.statusMessage}");
                return false;
            }

            _waypoints.AddRange(result.waypoints);
            _currentWaypointIndex = 0;
            _dwa.ResetState();
            routeRecovery?.ResetTimers();
            _smoothedApproachCap = _dwa.maxSpeed;

            Transform nowOrigin = GetOriginTransform();
            Vector2 nowPos2D = new Vector2(nowOrigin.position.x, nowOrigin.position.z);
            SnapToBestForwardWaypoint(nowPos2D);
            ResetStuckTracking(nowPos2D);

            _wasReverseLeg = _waypoints.Count > _currentWaypointIndex + 1 && _waypoints[_currentWaypointIndex + 1].isReverse;
            _hasActiveMission = true;
            UpdateRemainingDistanceAndLine(nowPos2D, nowPos2D);

            Debug.Log($"[{chosenMode}] Rota Hazır | Uzunluk: {result.pathLengthMeters:F1}m | Düğüm: {result.expandedNodes} | Süre: {result.computationTimeMs:F2} ms");
            return true;
        }

        public void WaitForPendingBenchmarkIfAny(int timeoutMs = 400)
        {
            if (_activeP1BenchmarkTask != null && !_activeP1BenchmarkTask.IsCompleted)
            {
                try { _activeP1BenchmarkTask.Wait(timeoutMs); }
                catch { /* İptal veya zaman aşımı yoksayılır */ }
            }
        }

        private void ResetStuckTracking(Vector2 currentPos)
        {
            _windowStartPos = currentPos;
            _windowTimer = 0f;
            _reverseTriggeredInWindowAt = -999f;
            IsBlockedStuck = false;
        }

        private void FixedUpdate()
        {
            float dt = Time.fixedDeltaTime;
            if (_replanCooldownTimer > 0f)
                _replanCooldownTimer -= dt;

            // Hareket halindeyken yeni rota hesaplanıyorsa (birkaç ms sürer) ani kazık fren yerine mevcut rotayı yumuşak takip et
            if (_isPlanningAsync && (!_hasActiveMission || _waypoints.Count == 0))
            {
                LastCommand = new VelocityCommand
                {
                    linearV = 0f,
                    angularW = 0f,
                    missionState = MissionState.Planning,
                    stateReason = "ASENKRON ROTA PLANLANIYOR..."
                };
                kinematics.ApplyVelocityCommand(0f, 0f, dt);
                return;
            }

            if (!_hasActiveMission || _waypoints.Count == 0)
            {
                if (_stuckAborted)
                {
                    LastCommand = new VelocityCommand
                    {
                        linearV = 0f,
                        angularW = 0f,
                        emergencyStop = true,
                        missionState = MissionState.FailedNoPath,
                        stateReason = "SIKIŞMA: Yeni hedef seçin veya Sıfırla (F5)"
                    };
                }
                else
                {
                    LastCommand = new VelocityCommand
                    {
                        linearV = 0f,
                        angularW = 0f,
                        missionState = CurrentMetrics.goalReached ? MissionState.GoalReached : MissionState.Idle,
                        stateReason = CurrentMetrics.goalReached ? "HEDEFE ULAŞILDI" : "BEKLEMEDE"
                    };
                }
                kinematics.ApplyVelocityCommand(0f, 0f, dt);
                return;
            }

            PerceptionSnapshot state = sensorHub.CurrentState;
            UpdateMetrics(state, dt);
            CheckKinematicCollisions();

            if (_stuckReplanCount > 0 && Vector2.Distance(state.position2D, _lastStuckPos) >= 8f)
                _stuckReplanCount = 0;

            Vector3 finalGoal = _waypoints[_waypoints.Count - 1].position;
            float finalGoalDist = Vector2.Distance(state.position2D, new Vector2(finalGoal.x, finalGoal.z));

            if (!_isPlanningAsync && finalGoalDist < 1.25f)
            {
                _hasActiveMission = false;
                RemainingRouteMeters = 0f;
                routeRecovery?.ResetTimers();
                CurrentMetrics.completed = true;
                CurrentMetrics.goalReached = true;
                if (pathRenderer != null) pathRenderer.positionCount = 0;

                LastCommand = new VelocityCommand
                {
                    linearV = 0f,
                    angularW = 0f,
                    missionState = MissionState.GoalReached,
                    stateReason = "HEDEFE ULAŞILDI"
                };
                kinematics.ApplyVelocityCommand(0f, 0f, dt);
                Debug.Log("[GÖREV] Hedefe başarıyla ulaşıldı.");
                return;
            }

            if (_wasRecovering && !_dwa.IsRecovering)
                SnapToBestForwardWaypoint(state.position2D);
            _wasRecovering = _dwa.IsRecovering;

            Vector2 lookahead2D = GetCornerSafeLookahead(
                state.position2D, state.currentSpeed, dt,
                out Vector2 nearestPathPoint, out bool isReverseLeg, out float integratedTurnDeg,
                out float approachSpeedCap, out float desiredSegmentHeadingRad);

            UpdateLaneStatusAndWrongWay(state, isReverseLeg, dt);

            if (_isPlanningAsync)
                approachSpeedCap = Mathf.Min(approachSpeedCap, 5.5f);

            if (isReverseLeg != _wasReverseLeg)
            {
                _wasReverseLeg = isReverseLeg;
                ResetStuckTracking(state.position2D);
            }

            bool forbidOvertake = IsNearIntersectionOrTurn(state.position2D, 36.0f);

            LastCommand = _dwa.ComputeControl(
                state, lookahead2D, nearestPathPoint, finalGoalDist, integratedTurnDeg,
                approachSpeedCap, isReverseLeg, LastCommand.angularW, desiredSegmentHeadingRad,
                sensorHub.RearMinDistance, sensorHub.RearLeftBlocked, sensorHub.RearCenterBlocked, sensorHub.RearRightBlocked,
                sensorHub.TrackedVehicles, forbidOvertake);

            if (LastCommand.emergencyStop && !_wasEmergencyStopped)
                CurrentMetrics.emergencyStopCount++;
            _wasEmergencyStopped = LastCommand.emergencyStop;

            kinematics.ApplyVelocityCommand(LastCommand.linearV, LastCommand.angularW, dt);
            UpdateRemainingDistanceAndLine(state.position2D, nearestPathPoint);

            if (!_isPlanningAsync)
                UpdateStuckAndReplan(state, lookahead2D, isReverseLeg, dt);
        }

        private void UpdateLaneStatusAndWrongWay(PerceptionSnapshot state, bool isReverseLeg, float dt)
        {
            if (gridBuilder == null) return;
            float midX = state.position2D.x + Mathf.Cos(state.headingRad) * 1.65f;
            float midZ = state.position2D.y + Mathf.Sin(state.headingRad) * 1.65f;

            if (!gridBuilder.TryGetLaneInfo(midX, midZ, out LaneCellType laneType, out float laneHeading, out _))
            {
                CurrentLaneType = LaneCellType.Free;
                CurrentLaneHeadingErrDeg = 0f;
                return;
            }

            CurrentLaneType = laneType;
            if (laneType == LaneCellType.Lane && !float.IsNaN(laneHeading))
            {
                float err = Mathf.Abs(Mathf.DeltaAngle(state.headingRad * Mathf.Rad2Deg, laneHeading * Mathf.Rad2Deg));
                CurrentLaneHeadingErrDeg = err;

                if (err > 100f && !_dwa.IsOvertaking && !isReverseLeg)
                    CurrentMetrics.wrongWaySeconds += dt;
            }
            else
            {
                CurrentLaneHeadingErrDeg = 0f;
            }
        }

        private bool IsNearIntersectionOrTurn(Vector2 egoPos2D, float checkHorizonMeters)
        {
            if (CurrentLaneType == LaneCellType.Intersection)
                return true;

            if (_waypoints.Count == 0 || _currentWaypointIndex >= _waypoints.Count)
                return false;

            float distAccum = 0f;
            Vector2 prev = egoPos2D;

            for (int i = _currentWaypointIndex; i < _waypoints.Count; i++)
            {
                Vector3 wpPos = _waypoints[i].position;
                Vector2 pt = new Vector2(wpPos.x, wpPos.z);
                distAccum += Vector2.Distance(prev, pt);
                if (distAccum > checkHorizonMeters)
                    break;

                if (_waypoints[i].isReverse || _waypoints[i].curvatureDeg >= 25f)
                    return true;

                if (gridBuilder != null &&
                    gridBuilder.TryGetLaneInfo(pt.x, pt.y, out LaneCellType lt, out _, out _) &&
                    lt == LaneCellType.Intersection)
                {
                    return true;
                }

                prev = pt;
            }

            return false;
        }

        private void UpdateMetrics(PerceptionSnapshot state, float dt)
        {
            CurrentMetrics.elapsedSeconds += dt;
            float stepMoved = Vector2.Distance(state.position2D, _lastMetricPos);
            if (stepMoved < 5.0f)
                CurrentMetrics.traveledMeters += stepMoved;
            _lastMetricPos = state.position2D;

            if (state.minObstacleDist < CurrentMetrics.minClearanceObserved)
                CurrentMetrics.minClearanceObserved = state.minObstacleDist;

            if (state.minObstacleDist < 0.25f)
                CurrentMetrics.safetyViolationCount++;
        }

        private void CheckKinematicCollisions()
        {
            if (_bodyCollider == null || !_hasActiveMission) return;

            Vector3 worldCenter = transform.TransformPoint(_bodyCollider.center);
            Vector3 scale = transform.lossyScale;
            Vector3 halfExtents = new Vector3(
                Mathf.Max(0.1f, _bodyCollider.size.x * Mathf.Abs(scale.x) * 0.5f - 0.03f),
                Mathf.Max(0.1f, _bodyCollider.size.y * Mathf.Abs(scale.y) * 0.5f - 0.05f),
                Mathf.Max(0.1f, _bodyCollider.size.z * Mathf.Abs(scale.z) * 0.5f - 0.03f));

            int hitCount = Physics.OverlapBoxNonAlloc(
                worldCenter, halfExtents, _overlapBuffer, transform.rotation, _collisionCheckMask, QueryTriggerInteraction.Ignore);

            float now = Time.time;
            for (int i = 0; i < hitCount; i++)
            {
                Collider col = _overlapBuffer[i];
                if (col == null || col.transform.root == transform.root)
                    continue;

                int id = col.GetInstanceID();
                if (_recentCollisionTimestamps.TryGetValue(id, out float lastTime) && now - lastTime < 1.5f)
                    continue;

                _recentCollisionTimestamps[id] = now;
                CurrentMetrics.collisionCount++;
                Debug.LogWarning($"[GÜVENLİK İHLALİ] Çarpışma kaydedildi: {col.gameObject.name}");
            }
        }

        private void OnCollisionEnter(Collision collision)
        {
            if (!_hasActiveMission || collision.collider == null) return;
            int id = collision.collider.GetInstanceID();
            float now = Time.time;
            if (_recentCollisionTimestamps.TryGetValue(id, out float lastTime) && now - lastTime < 1.5f)
                return;

            _recentCollisionTimestamps[id] = now;
            CurrentMetrics.collisionCount++;
            Debug.LogWarning($"[GÜVENLİK İHLALİ] Çarpışma kaydedildi: {collision.gameObject.name}");
        }

        private void UpdateStuckAndReplan(PerceptionSnapshot state, Vector2 lookahead2D, bool isReverseLeg, float dt)
        {
            bool isBusyOrRecovering = isReverseLeg || _dwa.IsRecovering || _dwa.IsOvertaking;
            bool isDynamicAvoiding = LastCommand.missionState == MissionState.DynamicAvoidance;

            if (routeRecovery != null && routeRecovery.ShouldRecoverRoute(
                    state.position2D, _waypoints, _activeGoalWorld,
                    _hasActiveMission, _isPlanningAsync, isBusyOrRecovering, dt,
                    _currentWaypointIndex, isDynamicAvoiding))
            {
                if (_replanCooldownTimer <= 0f)
                {
                    _replanCooldownTimer = replanCooldownSeconds;
                    CurrentMetrics.replanCount++;
                    ResetStuckTracking(state.position2D);
                    Debug.Log($"[Rota Kurtarma] Sapma ({routeRecovery.LastDeviationMeters:F1}m) süresi doldu -> Yeni rota hesaplanıyor.");
                    ReplanInternal(_stuckReplanCount >= 3);
                    return;
                }
            }

            bool waitingTraffic = _dwa.IsWaitingForTraffic;
            if (waitingTraffic)
            {
                // Trafiğe yol verirken geri vites / sıkışma sayacı dolmamalı
                _windowTimer = Mathf.Max(0f, _windowTimer - dt * 2f);
                _reverseTriggeredInWindowAt = 0f;
                _wasWaitingTraffic = true;
            }
            else if (_wasWaitingTraffic)
            {
                // Öndeki / çapraz araç geçtikten hemen sonra temiz kalkış penceresi ver
                _wasWaitingTraffic = false;
                ResetStuckTracking(state.position2D);
                return;
            }

            _windowTimer += dt;
            float netMoved = Vector2.Distance(state.position2D, _windowStartPos);

            if (netMoved >= minNetDisplacementMeters)
            {
                ResetStuckTracking(state.position2D);
                return;
            }

            if (!isReverseLeg && !waitingTraffic && _windowTimer >= reverseTriggerSeconds && _windowTimer - _reverseTriggeredInWindowAt > 2.4f)
            {
                _reverseTriggeredInWindowAt = _windowTimer;
                Vector2 toTarget = lookahead2D - state.position2D;
                float targetAngle = Mathf.Atan2(toTarget.y, toTarget.x);
                float signedDiff = Mathf.DeltaAngle(state.headingRad * Mathf.Rad2Deg, targetAngle * Mathf.Rad2Deg);
                _dwa.TriggerShortReverseEscape(state, signedDiff >= 0f ? 1f : -1f);
            }

            float activeStuckWindow = waitingTraffic ? 10.0f : (isReverseLeg ? stuckWindowSeconds + 2.0f : stuckWindowSeconds);
            if (_windowTimer >= activeStuckWindow)
            {
                IsBlockedStuck = true;
                ResetStuckTracking(state.position2D);

                if (_replanCooldownTimer <= 0f)
                {
                    _stuckReplanCount++;
                    _lastStuckPos = state.position2D;

                    if (_stuckReplanCount >= 5)
                    {
                        CancelMission();
                        _stuckAborted = true;
                        LastCommand = new VelocityCommand
                        {
                            linearV = 0f,
                            angularW = 0f,
                            emergencyStop = true,
                            missionState = MissionState.FailedNoPath,
                            stateReason = "SIKIŞMA: Yeni hedef seçin veya Sıfırla (F5)"
                        };
                        Debug.LogWarning("[Planlayıcı] Sıkışma sınırı aşıldı -> Görev durduruldu (F5 ile sıfırlayabilirsiniz).");
                        return;
                    }

                    _replanCooldownTimer = replanCooldownSeconds;
                    CurrentMetrics.replanCount++;
                    routeRecovery?.ResetTimers();
                    bool useRelaxed = _stuckReplanCount >= 3;
                    Debug.Log($"[Planlayıcı] Sıkışma tespit edildi (#{_stuckReplanCount}) -> Yeniden planlama ({(useRelaxed ? "Esnetilmiş" : "Şerit Kurallı")}).");
                    ReplanInternal(useRelaxed);
                }
            }
        }

        private void SnapToBestForwardWaypoint(Vector2 vehiclePos)
        {
            if (_waypoints.Count == 0) return;

            int bestIdx = _currentWaypointIndex;
            float bestDist = float.MaxValue;
            bool currentLegReverse = _currentWaypointIndex < _waypoints.Count - 1
                ? _waypoints[_currentWaypointIndex + 1].isReverse
                : _waypoints[_currentWaypointIndex].isReverse;

            int start = Mathf.Max(0, _currentWaypointIndex - 2);
            int end = Mathf.Min(_waypoints.Count - 1, _currentWaypointIndex + 10);

            for (int i = start; i <= end; i++)
            {
                if (i > _currentWaypointIndex && i < _waypoints.Count - 1 && _waypoints[i + 1].isReverse != currentLegReverse)
                    break;

                Vector2 wp = new Vector2(_waypoints[i].position.x, _waypoints[i].position.z);
                float d = Vector2.Distance(vehiclePos, wp);
                if (d < bestDist)
                {
                    bestDist = d;
                    bestIdx = i;
                }
            }

            _currentWaypointIndex = bestIdx;
        }

        private bool IsGearSwitchCusp(int wpIndex)
        {
            if (wpIndex <= 0 || wpIndex >= _waypoints.Count - 1) return false;
            return _waypoints[wpIndex].isReverse != _waypoints[wpIndex + 1].isReverse;
        }

        private Vector2 GetCornerSafeLookahead(
            Vector2 vehiclePos, float currentSpeed, float dt,
            out Vector2 nearestPathPoint, out bool isReverseLeg, out float integratedTurnDeg,
            out float approachSpeedCap, out float desiredSegmentHeadingRad)
        {
            integratedTurnDeg = 0f;
            float rawApproachCap = _dwa.maxSpeed;
            desiredSegmentHeadingRad = float.NaN;

            while (_currentWaypointIndex < _waypoints.Count - 1)
            {
                Vector2 curr = new Vector2(_waypoints[_currentWaypointIndex].position.x, _waypoints[_currentWaypointIndex].position.z);
                Vector2 next = new Vector2(_waypoints[_currentWaypointIndex + 1].position.x, _waypoints[_currentWaypointIndex + 1].position.z);
                float distToCurr = Vector2.Distance(vehiclePos, curr);

                if (IsGearSwitchCusp(_currentWaypointIndex))
                {
                    if (distToCurr < 1.8f && currentSpeed < 0.35f)
                    {
                        _cuspDwellTimer += dt;
                        if (_cuspDwellTimer >= 0.25f)
                        {
                            _currentWaypointIndex++;
                            _cuspDwellTimer = 0f;
                        }
                        else
                        {
                            break;
                        }
                    }
                    else if (_currentWaypointIndex > 0)
                    {
                        Vector2 prev = new Vector2(_waypoints[_currentWaypointIndex - 1].position.x, _waypoints[_currentWaypointIndex - 1].position.z);
                        Vector2 inDir = (curr - prev).normalized;
                        if (inDir.sqrMagnitude > 0.01f && Vector2.Dot(vehiclePos - curr, inDir) > 1.0f)
                        {
                            _currentWaypointIndex++;
                            _cuspDwellTimer = 0f;
                        }
                        else
                        {
                            _cuspDwellTimer = 0f;
                            break;
                        }
                    }
                    else
                    {
                        _cuspDwellTimer = 0f;
                        break;
                    }
                }
                else
                {
                    _cuspDwellTimer = 0f;
                    Vector2 segDir = (next - curr).normalized;
                    bool passedPlane = Vector2.Dot(vehiclePos - curr, segDir) > 0.25f && distToCurr < 4.5f;

                    if (distToCurr < 1.85f || passedPlane)
                        _currentWaypointIndex++;
                    else
                        break;
                }
            }

            Vector2 segA = new Vector2(_waypoints[_currentWaypointIndex].position.x, _waypoints[_currentWaypointIndex].position.z);
            if (_currentWaypointIndex < _waypoints.Count - 1)
            {
                Vector2 segB = new Vector2(_waypoints[_currentWaypointIndex + 1].position.x, _waypoints[_currentWaypointIndex + 1].position.z);
                Vector2 ab = segB - segA;
                float abLenSq = ab.sqrMagnitude;
                float tProj = abLenSq > 0.0001f ? Mathf.Clamp01(Vector2.Dot(vehiclePos - segA, ab) / abLenSq) : 0f;
                nearestPathPoint = segA + ab * tProj;

                isReverseLeg = _waypoints[_currentWaypointIndex + 1].isReverse;
                if (abLenSq > 0.0001f)
                {
                    desiredSegmentHeadingRad = isReverseLeg
                        ? Mathf.Atan2(-ab.y, -ab.x)
                        : Mathf.Atan2(ab.y, ab.x);
                }
            }
            else
            {
                nearestPathPoint = segA;
                isReverseLeg = _waypoints[_currentWaypointIndex].isReverse;
            }

            float targetLookahead = isReverseLeg
                ? Mathf.Clamp(2.6f + 0.4f * Mathf.Abs(currentSpeed), 2.6f, 4.0f)
                : Mathf.Clamp(Mathf.Max(minLookahead, currentSpeed * 1.15f), minLookahead, maxLookahead);

            // Hem ileri hem geri ayaklarda sıradaki vites değişim noktası (cusp) için hız sınırı uygula
            for (int i = _currentWaypointIndex; i < _waypoints.Count - 1; i++)
            {
                if (_waypoints[i + 1].isReverse != isReverseLeg)
                {
                    Vector2 cuspPt = new Vector2(_waypoints[i].position.x, _waypoints[i].position.z);
                    float distToCusp = Vector2.Distance(vehiclePos, cuspPt);
                    float cuspV = distToCusp > 0.6f
                        ? Mathf.Max(0.5f, Mathf.Sqrt(2f * 1.6f * (distToCusp - 0.6f)))
                        : 0.3f;
                    if (cuspV < rawApproachCap)
                        rawApproachCap = cuspV;
                    break;
                }
            }

            if (isReverseLeg)
                rawApproachCap = Mathf.Min(rawApproachCap, _dwa.maxReverseSpeed);

            if (!isReverseLeg)
            {
                float scanDist = 0f;
                Vector2 prevScan = vehiclePos;
                float cumulativeAngle = 0f;
                float effectiveHorizon = Mathf.Max(10.0f, turnScanHorizon);
                float gentleDecel = Mathf.Clamp(smoothBrakeDecel, 1.8f, 3.2f);

                for (int i = _currentWaypointIndex; i < _waypoints.Count - 1; i++)
                {
                    if (_waypoints[i + 1].isReverse != isReverseLeg)
                        break;

                    Vector2 a = new Vector2(_waypoints[i].position.x, _waypoints[i].position.z);
                    Vector2 b = new Vector2(_waypoints[i + 1].position.x, _waypoints[i + 1].position.z);
                    scanDist += Vector2.Distance(prevScan, a);
                    if (scanDist > effectiveHorizon) break;

                    float segCurv = _waypoints[i].curvatureDeg;
                    if (i > 0)
                    {
                        Vector2 p0 = new Vector2(_waypoints[i - 1].position.x, _waypoints[i - 1].position.z);
                        float geomAng = Vector2.Angle((a - p0).normalized, (b - a).normalized);
                        cumulativeAngle += Mathf.Max(geomAng, segCurv);

                        float effectiveAng = Mathf.Max(geomAng, Mathf.Max(segCurv, cumulativeAngle));
                        if (effectiveAng >= sharpCornerThresholdDeg)
                        {
                            integratedTurnDeg = Mathf.Max(integratedTurnDeg, effectiveAng);
                            float sharpnessT = Mathf.Clamp01((effectiveAng - sharpCornerThresholdDeg) / 65f);
                            float targetCornerV = Mathf.Lerp(8.33f, cornerEntrySpeed, sharpnessT);
                            if (effectiveAng > 85f)
                            {
                                float uturnT = Mathf.Clamp01((effectiveAng - 85f) / 65f);
                                targetCornerV = Mathf.Lerp(targetCornerV, 4.2f, uturnT);
                            }

                            float brakeDist = Mathf.Max(0f, scanDist - 2.0f);
                            float safeV = Mathf.Sqrt(targetCornerV * targetCornerV + 2f * gentleDecel * brakeDist);
                            if (safeV < rawApproachCap)
                                rawApproachCap = safeV;
                        }
                    }

                    prevScan = a;
                }
            }

            float capRate = rawApproachCap < _smoothedApproachCap ? 6.5f : 4.2f;
            _smoothedApproachCap = Mathf.MoveTowards(_smoothedApproachCap, rawApproachCap, capRate * dt);
            approachSpeedCap = _smoothedApproachCap;

            if (!isReverseLeg && integratedTurnDeg > 45f)
            {
                float blend = Mathf.InverseLerp(45f, 110f, integratedTurnDeg);
                float turnLook = Mathf.Clamp(currentSpeed * 0.90f, 3.8f, 5.0f);
                targetLookahead = Mathf.Lerp(targetLookahead, turnLook, blend);
            }

            Vector2 chosenTarget = new Vector2(_waypoints[_waypoints.Count - 1].position.x, _waypoints[_waypoints.Count - 1].position.z);
            bool foundTarget = false;
            float arcAccum = 0f;
            Vector2 prevPt = nearestPathPoint;

            for (int i = _currentWaypointIndex; i < _waypoints.Count - 1; i++)
            {
                if (_waypoints[i + 1].isReverse != isReverseLeg)
                {
                    chosenTarget = new Vector2(_waypoints[i].position.x, _waypoints[i].position.z);
                    foundTarget = true;
                    break;
                }

                Vector2 b = new Vector2(_waypoints[i + 1].position.x, _waypoints[i + 1].position.z);
                float segLen = Vector2.Distance(prevPt, b);
                if (arcAccum + segLen >= targetLookahead)
                {
                    float t = segLen > 0.0001f ? Mathf.Clamp01((targetLookahead - arcAccum) / segLen) : 1f;
                    chosenTarget = Vector2.Lerp(prevPt, b, t);
                    foundTarget = true;
                    break;
                }

                arcAccum += segLen;
                prevPt = b;
            }

            if (!foundTarget) return chosenTarget;

            if (!isReverseLeg && integratedTurnDeg > 72f)
            {
                Vector2 toChosen = chosenTarget - vehiclePos;
                float d = toChosen.magnitude;
                float tightTurnLookahead = Mathf.Clamp(currentSpeed * 0.95f, 7.2f, 9.5f);
                if (d > tightTurnLookahead && d > 0.01f)
                    chosenTarget = vehiclePos + toChosen.normalized * tightTurnLookahead;
            }

            return chosenTarget;
        }

        private void UpdateRemainingDistanceAndLine(Vector2 egoPos2D, Vector2 nearestPathPt2D)
        {
            if (_waypoints.Count == 0)
            {
                RemainingRouteMeters = 0f;
                if (pathRenderer != null) pathRenderer.positionCount = 0;
                return;
            }

            int nextIdx = Mathf.Min(_waypoints.Count - 1, _currentWaypointIndex + 1);
            Vector2 nextWp = new Vector2(_waypoints[nextIdx].position.x, _waypoints[nextIdx].position.z);
            float rem = Vector2.Distance(nearestPathPt2D, nextWp);
            for (int i = nextIdx; i < _waypoints.Count - 1; i++)
            {
                Vector2 a = new Vector2(_waypoints[i].position.x, _waypoints[i].position.z);
                Vector2 b = new Vector2(_waypoints[i + 1].position.x, _waypoints[i + 1].position.z);
                rem += Vector2.Distance(a, b);
            }
            RemainingRouteMeters = rem;

            if (pathRenderer == null) return;
            pathRenderer.enabled = showPathLine;
            if (!showPathLine) return;

            if (!trimPassedPathLine || _currentWaypointIndex >= _waypoints.Count - 1)
            {
                pathRenderer.positionCount = _waypoints.Count;
                for (int i = 0; i < _waypoints.Count; i++)
                    pathRenderer.SetPosition(i, _waypoints[i].position + Vector3.up * 0.25f);
                return;
            }

            int remainingNodes = _waypoints.Count - (_currentWaypointIndex + 1);
            pathRenderer.positionCount = remainingNodes + 1;
            float baseY = _waypoints[_currentWaypointIndex].position.y + 0.25f;
            pathRenderer.SetPosition(0, new Vector3(nearestPathPt2D.x, baseY, nearestPathPt2D.y));
            for (int i = 0; i < remainingNodes; i++)
            {
                Vector3 wp = _waypoints[_currentWaypointIndex + 1 + i].position;
                pathRenderer.SetPosition(i + 1, wp + Vector3.up * 0.25f);
            }
        }
    }
}

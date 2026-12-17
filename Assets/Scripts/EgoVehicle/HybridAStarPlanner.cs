using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;

namespace DRZN
{
    public struct PlannerMapSnapshot
    {
        public bool[] walkableFlat;
        public byte[] cellStates;
        public float[] obstacleDistMeters;
        public int width;
        public int height;
        public Vector2 worldOrigin;
        public float cellSize;
        public float vehicleHalfWidth;

        public bool[] coarseWalkable;
        public int coarseWidth;
        public int coarseHeight;
        public float coarseCellSize;
        public int coarseStride;

        public byte[] laneTypes;
        public float[] laneHeadingRad;
        public float[] laneCenterError;
        public int laneWidth;
        public int laneHeight;
        public float laneCellSize;

        public static PlannerMapSnapshot FromBuilder(GridMapBuilder builder)
        {
            return new PlannerMapSnapshot
            {
                walkableFlat = builder.WalkableFlat,
                cellStates = builder.CellStates,
                obstacleDistMeters = builder.ObstacleDistMeters,
                width = builder.Width,
                height = builder.Height,
                worldOrigin = builder.worldOrigin,
                cellSize = builder.cellSize,
                vehicleHalfWidth = builder.vehicleHalfWidth,
                coarseWalkable = builder.CoarseWalkable != null ? builder.CoarseWalkable : builder.WalkableFlat,
                coarseWidth = builder.CoarseWalkable != null ? builder.CoarseWidth : builder.Width,
                coarseHeight = builder.CoarseWalkable != null ? builder.CoarseHeight : builder.Height,
                coarseCellSize = builder.CoarseWalkable != null ? builder.CoarseCellSize : builder.cellSize,
                coarseStride = builder.CoarseWalkable != null ? Mathf.Max(1, builder.CoarseStride) : 1,
                laneTypes = builder.LaneTypes,
                laneHeadingRad = builder.LaneHeadingRad,
                laneCenterError = builder.LaneCenterError,
                laneWidth = builder.LaneWidth,
                laneHeight = builder.LaneHeight,
                laneCellSize = Mathf.Max(0.5f, builder.laneCellSize)
            };
        }
    }

    public class HybridAStarPlanner
    {
        public float wheelbase = 3.1f;
        public float maxSteeringAngleDeg = 40f;
        public float stepLength = 2.5f;
        public float reverseStepLength = 2.4f;
        public float goalTolerance = 1.8f;
        public int maxIterations = 30000;
        public float heuristicWeight = 1.35f;

        [Header("Şerit ve Geri Vites Maliyetleri")]
        public bool enforceRightLane = true;
        public float rearCircleOffset = -0.35f;
        public float midCircleOffset = 1.65f;
        public float frontCircleOffset = 3.55f;

        public float steerPenalty = 0.12f;
        public float steerChangePenalty = 0.22f;
        public float reversePenalty = 4.2f;
        public float gearSwitchPenalty = 9.5f;

        private const float TargetStateCellMeters = 0.85f;
        private const int HeadingBins = 48;
        private const int MaxPooledNodes = 64000;
        private const float Sqrt2 = 1.4142135f;

        private static readonly float[] ForwardSteers = { -1f, -0.55f, -0.22f, 0f, 0.22f, 0.55f, 1f };
        private static readonly float[] ReverseSteers = { -1f, -0.55f, 0f, 0.55f, 1f };
        private static readonly int[] DijkDx = { 1, -1, 0, 0, 1, 1, -1, -1 };
        private static readonly int[] DijkDy = { 0, 0, 1, -1, 1, -1, 1, -1 };

        // 8-yönlü şerit sezgisel adımları: k = 0..7 => k*45° (x=cos, z=sin)
        private static readonly int[] LaneOffX = { 1, 1, 0, -1, -1, -1, 0, 1 };
        private static readonly int[] LaneOffZ = { 0, 1, 1, 1, 0, -1, -1, -1 };
        private static readonly float[] LaneStepFactor = { 1f, Sqrt2, 1f, Sqrt2, 1f, Sqrt2, 1f, Sqrt2 };
        private static readonly float[] LaneBinDeg = { 0f, 45f, 90f, 135f, 180f, 225f, 270f, 315f };

        private struct NodeRecord
        {
            public float x;
            public float z;
            public float theta;
            public bool isReverse;
            public bool inMarginEscape;
            public int steerIndex;
            public float g;
            public float h;
            public int parentIndex;
        }

        private NodeRecord[] _nodePool;
        private int _nodeCount;

        private float[] _holonomicDist;
        private int[] _holonomicGen;

        private float[] _laneHDist;
        private int[] _laneHGen;

        private float[] _stateBestG;
        private int[] _stateGen;
        private int _stateGridW;
        private int _stateGridH;
        private float _stateCellSize;
        private int _generation = 1;

        private readonly List<(int nodeIdx, float f)> _openHeap = new List<(int nodeIdx, float f)>(4096);
        private readonly List<(int cellIdx, float d)> _dijkHeap = new List<(int cellIdx, float d)>(8192);
        private readonly object _plannerLock = new object();

        // Geçiş bazlı kilit içi durum alanları
        private bool _passStrict;
        private bool _passHasGoalHeading;
        private float _passGoalHeading;
        private bool _passAllowOffroad;
        private bool _passStartViolates;
        private int _passLaneHGen;
        private Vector2 _passStart2D;
        private Vector2 _passGoal2D;

        private void EnsureBuffers(in PlannerMapSnapshot map)
        {
            if (_nodePool == null)
                _nodePool = new NodeRecord[MaxPooledNodes];

            int coarseCells = map.coarseWidth * map.coarseHeight;
            if (_holonomicDist == null || _holonomicDist.Length != coarseCells)
            {
                _holonomicDist = new float[coarseCells];
                _holonomicGen = new int[coarseCells];
            }

            if (map.laneTypes != null && map.laneWidth > 0 && map.laneHeight > 0)
            {
                int laneStates = map.laneWidth * map.laneHeight * 8;
                if (_laneHDist == null || _laneHDist.Length != laneStates)
                {
                    _laneHDist = new float[laneStates];
                    _laneHGen = new int[laneStates];
                }
            }

            _stateCellSize = Mathf.Max(map.cellSize, TargetStateCellMeters);
            _stateGridW = Mathf.Max(1, Mathf.CeilToInt((map.width * map.cellSize) / _stateCellSize));
            _stateGridH = Mathf.Max(1, Mathf.CeilToInt((map.height * map.cellSize) / _stateCellSize));

            int totalStates = _stateGridW * _stateGridH * HeadingBins * 2;
            if (_stateBestG == null || _stateBestG.Length != totalStates)
            {
                _stateBestG = new float[totalStates];
                _stateGen = new int[totalStates];
            }

            if (_generation > int.MaxValue - 32)
            {
                Array.Clear(_holonomicGen, 0, _holonomicGen.Length);
                Array.Clear(_stateGen, 0, _stateGen.Length);
                if (_laneHGen != null)
                    Array.Clear(_laneHGen, 0, _laneHGen.Length);
                _generation = 1;
            }
        }

        public Task<HybridPathPlanResult> FindPathAsync(
            PlannerMapSnapshot map, Vector3 startWorld, float startHeadingRad, Vector3 goalWorld, CancellationToken token)
        {
            return FindPathAsync(map, startWorld, startHeadingRad, goalWorld, false, token);
        }

        public Task<HybridPathPlanResult> FindPathAsync(
            PlannerMapSnapshot map, Vector3 startWorld, float startHeadingRad, Vector3 goalWorld, bool forceRelaxed, CancellationToken token)
        {
            return Task.Run(() =>
            {
                lock (_plannerLock)
                {
                    return FindPathInternal(map, startWorld, startHeadingRad, goalWorld, forceRelaxed, token);
                }
            }, token);
        }

        public Task<HybridPathPlanResult> FindPathAsync(
            bool[] walkableFlat, int width, int height, Vector2 worldOrigin, float cellSize,
            Vector3 startWorld, float startHeadingRad, Vector3 goalWorld, CancellationToken token)
        {
            PlannerMapSnapshot fallbackMap = BuildFallbackSnapshot(walkableFlat, width, height, worldOrigin, cellSize);
            return FindPathAsync(fallbackMap, startWorld, startHeadingRad, goalWorld, false, token);
        }

        public HybridPathPlanResult FindPathSync(
            PlannerMapSnapshot map, Vector3 startWorld, float startHeadingRad, Vector3 goalWorld, bool forceRelaxed = false)
        {
            lock (_plannerLock)
            {
                return FindPathInternal(map, startWorld, startHeadingRad, goalWorld, forceRelaxed, CancellationToken.None);
            }
        }

        public HybridPathPlanResult FindPathSync(
            bool[] walkableFlat, int width, int height, Vector2 worldOrigin, float cellSize,
            Vector3 startWorld, float startHeadingRad, Vector3 goalWorld, bool forceRelaxed = false)
        {
            PlannerMapSnapshot fallbackMap = BuildFallbackSnapshot(walkableFlat, width, height, worldOrigin, cellSize);
            return FindPathSync(fallbackMap, startWorld, startHeadingRad, goalWorld, forceRelaxed);
        }

        private static PlannerMapSnapshot BuildFallbackSnapshot(bool[] walkableFlat, int width, int height, Vector2 worldOrigin, float cellSize)
        {
            return new PlannerMapSnapshot
            {
                walkableFlat = walkableFlat,
                cellStates = null,
                obstacleDistMeters = null,
                width = width,
                height = height,
                worldOrigin = worldOrigin,
                cellSize = cellSize,
                vehicleHalfWidth = 1.0f,
                coarseWalkable = walkableFlat,
                coarseWidth = width,
                coarseHeight = height,
                coarseCellSize = cellSize,
                coarseStride = 1,
                laneTypes = null
            };
        }

        public void WarmupBuffers(in PlannerMapSnapshot map)
        {
            lock (_plannerLock)
            {
                EnsureBuffers(map);
            }
        }

        private HybridPathPlanResult FindPathInternal(
            PlannerMapSnapshot map, Vector3 startWorld, float startHeadingRad, Vector3 goalWorld, bool forceRelaxed, CancellationToken token)
        {
            EnsureBuffers(map);
            Stopwatch sw = Stopwatch.StartNew();

            Vector2 start2D = new Vector2(startWorld.x, startWorld.z);
            Vector2 goal2D = new Vector2(goalWorld.x, goalWorld.z);

            if (!IsInsideMap(map, goal2D.x, goal2D.y) || !IsInsideMap(map, start2D.x, start2D.y))
            {
                sw.Stop();
                return new HybridPathPlanResult
                {
                    success = false,
                    computationTimeMs = sw.Elapsed.TotalMilliseconds,
                    statusMessage = "ROTA YOK: Hedef veya başlangıç harita sınırları dışında."
                };
            }

            if (!IsPointWalkable(map, goal2D.x, goal2D.y))
            {
                if (TryFindNearestWalkablePoint(map, goal2D, 3.75f, out Vector2 snappedGoal2D))
                {
                    goal2D = snappedGoal2D;
                    goalWorld = new Vector3(goal2D.x, goalWorld.y, goal2D.y);
                }
                else
                {
                    sw.Stop();
                    return new HybridPathPlanResult
                    {
                        success = false,
                        computationTimeMs = sw.Elapsed.TotalMilliseconds,
                        statusMessage = "ROTA YOK: Hedef nokta engel üzerinde veya kaldırıma çok yakın."
                    };
                }
            }

            Vector2 holoStart2D = start2D;
            if (!IsPointWalkable(map, start2D.x, start2D.y))
            {
                if (!TryFindNearestWalkablePoint(map, start2D, 5.5f, out holoStart2D))
                {
                    sw.Stop();
                    return new HybridPathPlanResult
                    {
                        success = false,
                        computationTimeMs = sw.Elapsed.TotalMilliseconds,
                        statusMessage = "ROTA BULUNAMADI: Araç tamamen kapalı engel içinde."
                    };
                }
            }

            int startCx = Mathf.Clamp(Mathf.FloorToInt((holoStart2D.x - map.worldOrigin.x) / map.coarseCellSize), 0, map.coarseWidth - 1);
            int startCy = Mathf.Clamp(Mathf.FloorToInt((holoStart2D.y - map.worldOrigin.y) / map.coarseCellSize), 0, map.coarseHeight - 1);
            int goalCx = Mathf.Clamp(Mathf.FloorToInt((goal2D.x - map.worldOrigin.x) / map.coarseCellSize), 0, map.coarseWidth - 1);
            int goalCy = Mathf.Clamp(Mathf.FloorToInt((goal2D.y - map.worldOrigin.y) / map.coarseCellSize), 0, map.coarseHeight - 1);

            _generation++;
            int distGen = _generation;
            ComputeGuidedHolonomicField(map, startCx, startCy, goalCx, goalCy, distGen, padMeters: 95f, slackAfterStartMeters: 85f);

            int startCoarseIdx = startCx * map.coarseHeight + startCy;
            if (_holonomicGen[startCoarseIdx] != distGen)
            {
                _generation++;
                distGen = _generation;
                ComputeGuidedHolonomicField(map, startCx, startCy, goalCx, goalCy, distGen, padMeters: 999f, slackAfterStartMeters: 120f);
            }

            if (_holonomicGen[startCoarseIdx] != distGen)
            {
                sw.Stop();
                return new HybridPathPlanResult
                {
                    success = false,
                    computationTimeMs = sw.Elapsed.TotalMilliseconds,
                    statusMessage = "ROTA BULUNAMADI: Hedefe ulaşan fiziksel yol yok."
                };
            }

            GetLane(map, start2D.x, start2D.y, out LaneCellType startLaneType, out _, out _);
            GetLane(map, goal2D.x, goal2D.y, out LaneCellType goalLaneType, out float goalLaneHeading, out _);
            _passAllowOffroad = (startLaneType == LaneCellType.Offroad || goalLaneType == LaneCellType.Offroad);
            _passStart2D = start2D;
            _passGoal2D = goal2D;

            int primaryExpanded = 0;

            if (!forceRelaxed && enforceRightLane && map.laneTypes != null)
            {
                bool hasGoalHeading = (goalLaneType == LaneCellType.Lane || goalLaneType == LaneCellType.DeadEnd) &&
                                      !float.IsNaN(goalLaneHeading);
                float normStartTheta = NormalizeAngle(startHeadingRad);

                _generation++;
                int laneHGen = _generation;
                ComputeLaneHeuristic(map, goal2D, hasGoalHeading, goalLaneHeading, start2D, laneHGen);

                _passStrict = true;
                _passHasGoalHeading = hasGoalHeading;
                _passGoalHeading = goalLaneHeading;
                _passLaneHGen = laneHGen;
                _passStartViolates = EvaluateLaneRules(map, startWorld.x, startWorld.z, normStartTheta, false, true, false, stepLength, out _);

                HybridPathPlanResult strictResult = RunSearchPass(
                    map, startWorld, normStartTheta, goalWorld, startCoarseIdx, distGen,
                    reversePenalty, gearSwitchPenalty,
                    Mathf.Max(30000, maxIterations), sw, token,
                    "Hibrit A* (Şerit Kurallı) rotası oluşturuldu.");

                primaryExpanded = strictResult.expandedNodes;
                if (strictResult.success || token.IsCancellationRequested)
                    return strictResult;
            }

            // Esnetilmiş geçiş: tam kapsamlı holonomik alan, yumuşak şerit cezaları, serbest geri vites
            _generation++;
            distGen = _generation;
            ComputeGuidedHolonomicField(map, startCx, startCy, goalCx, goalCy, distGen, padMeters: 999f, slackAfterStartMeters: 220f);

            _passStrict = false;
            _passHasGoalHeading = false;
            _passGoalHeading = 0f;
            _passLaneHGen = 0;
            _passStartViolates = false;

            HybridPathPlanResult relaxedResult = RunSearchPass(
                map, startWorld, NormalizeAngle(startHeadingRad), goalWorld, startCoarseIdx, distGen,
                2.2f, 4.0f,
                Mathf.Max(24000, maxIterations), sw, token,
                "Hibrit A* (Esnetilmiş Kurallar – Dar Alan Manevrası) rotası oluşturuldu.");

            if (relaxedResult.success)
                return relaxedResult;

            sw.Stop();
            return new HybridPathPlanResult
            {
                success = false,
                expandedNodes = primaryExpanded + relaxedResult.expandedNodes,
                computationTimeMs = sw.Elapsed.TotalMilliseconds,
                statusMessage = "ROTA BULUNAMADI: Fiziksel dönüş alanı yetersiz."
            };
        }

        private static void GetLane(in PlannerMapSnapshot map, float x, float z, out LaneCellType type, out float heading, out float centerErr)
        {
            if (map.laneTypes == null || map.laneWidth <= 0 || map.laneHeight <= 0)
            {
                type = LaneCellType.Free;
                heading = float.NaN;
                centerErr = 0f;
                return;
            }

            int lx = Mathf.FloorToInt((x - map.worldOrigin.x) / map.laneCellSize);
            int lz = Mathf.FloorToInt((z - map.worldOrigin.y) / map.laneCellSize);
            if ((uint)lx >= (uint)map.laneWidth || (uint)lz >= (uint)map.laneHeight)
            {
                type = LaneCellType.Free;
                heading = float.NaN;
                centerErr = 0f;
                return;
            }

            int idx = lx * map.laneHeight + lz;
            type = (LaneCellType)map.laneTypes[idx];
            heading = map.laneHeadingRad[idx];
            centerErr = map.laneCenterError[idx];
        }

        private bool EvaluateLaneRules(
            in PlannerMapSnapshot map, float x, float z, float theta, bool reverse,
            bool strict, bool graceActive, float step, out float laneCost)
        {
            laneCost = 0f;
            if (map.laneTypes == null) return false;

            float cosT = Mathf.Cos(theta);
            float sinT = Mathf.Sin(theta);
            float thetaDeg = theta * Mathf.Rad2Deg;

            // 1-2. Orta ve ön şasi noktalarını örnekle
            LaneCellType midType = LaneCellType.Free;
            for (int s = 0; s < 2; s++)
            {
                bool isMid = s == 0;
                float offset = isMid ? midCircleOffset : frontCircleOffset;
                GetLane(map, x + cosT * offset, z + sinT * offset, out LaneCellType lType, out float lHead, out float cErr);

                if (isMid) midType = lType;

                if (lType == LaneCellType.Offroad && !_passAllowOffroad)
                    return true;

                if (lType == LaneCellType.Lane && !float.IsNaN(lHead))
                {
                    float err = Mathf.Abs(Mathf.DeltaAngle(thetaDeg, lHead * Mathf.Rad2Deg));
                    if (err > 80f)
                    {
                        if (strict && !graceActive)
                            return true;
                        laneCost += 6f * step;
                    }
                    else if (isMid)
                    {
                        laneCost += (err / 80f) * 0.35f * step;
                    }
                }

                if (isMid && lType == LaneCellType.Lane)
                {
                    laneCost += 0.55f * Mathf.Min(1f, cErr / 1.6f) * step;
                }
            }

            // 3. Katı modda geri vites yalnızca kavşak, çıkmaz sokak, serbest alan veya ters yön başlangıç toleransında (grace) serbesttir
            if (strict && reverse && !graceActive)
            {
                bool zoneAllowsReverse = midType == LaneCellType.Intersection ||
                                         midType == LaneCellType.DeadEnd ||
                                         midType == LaneCellType.Free;
                if (!zoneAllowsReverse)
                    return true;
            }

            return false;
        }

        private bool IsLaneCellTraversable(in PlannerMapSnapshot map, int lx, int lz)
        {
            if ((uint)lx >= (uint)map.laneWidth || (uint)lz >= (uint)map.laneHeight)
                return false;

            LaneCellType lt = (LaneCellType)map.laneTypes[lx * map.laneHeight + lz];
            if (lt == LaneCellType.Blocked || lt == LaneCellType.Offroad)
                return false;

            float wx = map.worldOrigin.x + (lx + 0.5f) * map.laneCellSize;
            float wz = map.worldOrigin.y + (lz + 0.5f) * map.laneCellSize;
            return IsPointWalkable(map, wx, wz);
        }

        private bool IsLaneHeadingAllowed(in PlannerMapSnapshot map, int cellIdx, int k)
        {
            if ((LaneCellType)map.laneTypes[cellIdx] != LaneCellType.Lane)
                return true;

            float headingRad = map.laneHeadingRad[cellIdx];
            if (float.IsNaN(headingRad))
                return true;

            float err = Mathf.Abs(Mathf.DeltaAngle(LaneBinDeg[k], headingRad * Mathf.Rad2Deg));
            return err <= 80f;
        }

        private void ComputeLaneHeuristic(
            in PlannerMapSnapshot map, Vector2 goal2D, bool hasGoalHeading, float goalHeading, Vector2 start2D, int gen)
        {
            _dijkHeap.Clear();

            int lw = map.laneWidth;
            int lh = map.laneHeight;
            float lCell = map.laneCellSize;

            int goalLx = Mathf.Clamp(Mathf.FloorToInt((goal2D.x - map.worldOrigin.x) / lCell), 0, lw - 1);
            int goalLz = Mathf.Clamp(Mathf.FloorToInt((goal2D.y - map.worldOrigin.y) / lCell), 0, lh - 1);
            int startLx = Mathf.Clamp(Mathf.FloorToInt((start2D.x - map.worldOrigin.x) / lCell), 0, lw - 1);
            int startLz = Mathf.Clamp(Mathf.FloorToInt((start2D.y - map.worldOrigin.y) / lCell), 0, lh - 1);

            // Hedefi 3 hücre yarıçapı içinde en yakın geçilebilir şerit hücresine oturt
            int seedLx = goalLx;
            int seedLz = goalLz;
            if (!IsLaneCellTraversable(map, seedLx, seedLz))
            {
                int bestDistSq = int.MaxValue;
                bool foundSeed = false;
                for (int dx = -3; dx <= 3; dx++)
                {
                    int nx = goalLx + dx;
                    if ((uint)nx >= (uint)lw) continue;
                    for (int dz = -3; dz <= 3; dz++)
                    {
                        int nz = goalLz + dz;
                        if ((uint)nz >= (uint)lh) continue;
                        int dSq = dx * dx + dz * dz;
                        if (dSq < bestDistSq && IsLaneCellTraversable(map, nx, nz))
                        {
                            bestDistSq = dSq;
                            seedLx = nx;
                            seedLz = nz;
                            foundSeed = true;
                        }
                    }
                }
                if (!foundSeed) return;
            }

            int seedCell = seedLx * lh + seedLz;
            float goalHeadDeg = goalHeading * Mathf.Rad2Deg;
            bool anySeeded = false;

            for (int k = 0; k < 8; k++)
            {
                if (hasGoalHeading && Mathf.Abs(Mathf.DeltaAngle(LaneBinDeg[k], goalHeadDeg)) > 50f)
                    continue;
                int state = seedCell * 8 + k;
                _laneHGen[state] = gen;
                _laneHDist[state] = 0f;
                DijkPush((state, 0f));
                anySeeded = true;
            }

            if (!anySeeded)
            {
                for (int k = 0; k < 8; k++)
                {
                    int state = seedCell * 8 + k;
                    _laneHGen[state] = gen;
                    _laneHDist[state] = 0f;
                    DijkPush((state, 0f));
                }
            }

            int startCell = startLx * lh + startLz;
            float cutoff = float.PositiveInfinity;
            int pops = 0;
            const int maxPops = 700000;

            while (_dijkHeap.Count > 0 && pops < maxPops)
            {
                var curr = DijkPop();
                if (curr.d > cutoff)
                    break;

                int state = curr.cellIdx;
                if (_laneHGen[state] == gen && curr.d > _laneHDist[state] + 0.0005f)
                    continue;

                pops++;
                int cell = state >> 3;
                int k = state & 7;

                if (cell == startCell && float.IsPositiveInfinity(cutoff))
                    cutoff = curr.d + 60f;

                if (!IsLaneHeadingAllowed(map, cell, k))
                    continue;

                int cx = cell / lh;
                int cz = cell - cx * lh;
                int px = cx - LaneOffX[k];
                int pz = cz - LaneOffZ[k];

                if (!IsLaneCellTraversable(map, px, pz))
                    continue;

                int pCell = px * lh + pz;
                float stepLen = LaneStepFactor[k] * lCell;

                for (int dBin = -1; dBin <= 1; dBin++)
                {
                    int kp = (k + dBin) & 7;
                    if (!IsLaneHeadingAllowed(map, pCell, kp))
                        continue;

                    float nd = curr.d + stepLen + (kp != k ? 0.3f : 0f);
                    int pState = pCell * 8 + kp;

                    if (_laneHGen[pState] != gen || nd < _laneHDist[pState])
                    {
                        _laneHGen[pState] = gen;
                        _laneHDist[pState] = nd;
                        DijkPush((pState, nd));
                    }
                }
            }
        }

        private float SampleLaneH(in PlannerMapSnapshot map, float x, float z, float theta, int gen)
        {
            if (map.laneTypes == null || _laneHGen == null) return float.NaN;

            int lx = Mathf.FloorToInt((x - map.worldOrigin.x) / map.laneCellSize);
            int lz = Mathf.FloorToInt((z - map.worldOrigin.y) / map.laneCellSize);
            if ((uint)lx >= (uint)map.laneWidth || (uint)lz >= (uint)map.laneHeight)
                return float.NaN;

            int cell = lx * map.laneHeight + lz;
            float deg = theta * Mathf.Rad2Deg;
            if (deg < 0f) deg += 360f;
            int bin = Mathf.RoundToInt(deg * (1f / 45f)) & 7;

            int state = cell * 8 + bin;
            if (_laneHGen[state] == gen)
                return _laneHDist[state];

            float bestAdj = float.PositiveInfinity;
            int sLeft = cell * 8 + ((bin + 7) & 7);
            int sRight = cell * 8 + ((bin + 1) & 7);
            if (_laneHGen[sLeft] == gen && _laneHDist[sLeft] < bestAdj)
                bestAdj = _laneHDist[sLeft];
            if (_laneHGen[sRight] == gen && _laneHDist[sRight] < bestAdj)
                bestAdj = _laneHDist[sRight];

            return float.IsPositiveInfinity(bestAdj) ? float.NaN : bestAdj + 3f;
        }

        private HybridPathPlanResult RunSearchPass(
            in PlannerMapSnapshot map,
            Vector3 startWorld, float startHeadingRad, Vector3 goalWorld, int startCoarseIdx, int distGen,
            float activeReversePenalty, float activeGearSwitchPenalty, int iterLimit,
            Stopwatch sw, CancellationToken token, string successMsg)
        {
            _generation++;
            int stateGen = _generation;
            _nodeCount = 0;
            _openHeap.Clear();

            Vector2 start2D = new Vector2(startWorld.x, startWorld.z);
            Vector2 goal2D = new Vector2(goalWorld.x, goalWorld.z);

            float normStartTheta = NormalizeAngle(startHeadingRad);
            bool startStrictlyWalkable = IsChassisValid(map, startWorld.x, startWorld.z, normStartTheta);

            float startH = _passStrict ? SampleLaneH(map, startWorld.x, startWorld.z, normStartTheta, _passLaneHGen) : float.NaN;
            if (float.IsNaN(startH))
                startH = _holonomicDist[startCoarseIdx] + (_passStrict ? 40f : 0f);

            int startNodeIdx = AllocateNode(new NodeRecord
            {
                x = startWorld.x,
                z = startWorld.z,
                theta = normStartTheta,
                isReverse = false,
                inMarginEscape = !startStrictlyWalkable,
                steerIndex = 3,
                g = 0f,
                h = Mathf.Max(startH, Vector2.Distance(start2D, goal2D)) * heuristicWeight,
                parentIndex = -1
            });

            int startStateKey = GetStateKey(map, startWorld.x, startWorld.z, normStartTheta, false);
            if (startStateKey >= 0)
            {
                _stateGen[startStateKey] = stateGen;
                _stateBestG[startStateKey] = 0f;
            }

            OpenPush((startNodeIdx, _nodePool[startNodeIdx].h));

            float maxSteerRad = maxSteeringAngleDeg * Mathf.Deg2Rad;
            int expanded = 0;

            while (_openHeap.Count > 0 && expanded < iterLimit && _nodeCount < MaxPooledNodes - 16)
            {
                if ((expanded & 127) == 0 && token.IsCancellationRequested)
                {
                    sw.Stop();
                    return new HybridPathPlanResult { success = false, statusMessage = "Planlama iptal edildi." };
                }

                var top = OpenPop();
                int currIdx = top.nodeIdx;
                NodeRecord current = _nodePool[currIdx];

                int currKey = GetStateKey(map, current.x, current.z, current.theta, current.isReverse);
                if (currKey >= 0 && _stateGen[currKey] == stateGen && current.g > _stateBestG[currKey] + 0.05f)
                    continue;

                Vector2 currPos = new Vector2(current.x, current.z);
                float distToGoal = Vector2.Distance(currPos, goal2D);

                if (distToGoal <= goalTolerance &&
                    (!_passStrict || !_passHasGoalHeading || Mathf.Abs(Mathf.DeltaAngle(current.theta * Mathf.Rad2Deg, _passGoalHeading * Mathf.Rad2Deg)) <= 35f))
                {
                    List<PathWaypoint> rawPath = ReconstructWorldPath(currIdx, goalWorld);
                    List<PathWaypoint> cleanPath = SmoothAndAnnotateCurvature(map, rawPath);
                    sw.Stop();
                    return new HybridPathPlanResult
                    {
                        success = true,
                        waypoints = cleanPath,
                        pathLengthMeters = ComputeTotalLength(cleanPath),
                        expandedNodes = expanded,
                        computationTimeMs = sw.Elapsed.TotalMilliseconds,
                        statusMessage = successMsg
                    };
                }

                if (!current.isReverse && !current.inMarginEscape &&
                    TryAnalyticOrDirectShootToGoal(map, currPos, current.theta, goal2D, maxSteerRad, out List<PathWaypoint> shootSegment))
                {
                    List<PathWaypoint> rawPath = ReconstructWorldPathWithTail(currIdx, shootSegment);
                    List<PathWaypoint> cleanPath = SmoothAndAnnotateCurvature(map, rawPath);
                    sw.Stop();
                    return new HybridPathPlanResult
                    {
                        success = true,
                        waypoints = cleanPath,
                        pathLengthMeters = ComputeTotalLength(cleanPath),
                        expandedNodes = expanded,
                        computationTimeMs = sw.Elapsed.TotalMilliseconds,
                        statusMessage = successMsg
                    };
                }

                expanded++;

                ExpandDirection(
                    currIdx, current, false, ForwardSteers, stepLength, distToGoal, maxSteerRad,
                    map, start2D, goal2D, distGen, stateGen,
                    activeReversePenalty, activeGearSwitchPenalty);

                bool allowReverseHere;
                if (_passStrict)
                {
                    allowReverseHere = true; // Geri vites izni EvaluateLaneRules içinde bölgeye göre belirlenir
                }
                else
                {
                    float distFromStart = Vector2.Distance(currPos, start2D);
                    allowReverseHere = current.isReverse || current.inMarginEscape || distFromStart < 26f || distToGoal < 28f ||
                                       !IsPointWalkable(map,
                                           current.x + Mathf.Cos(current.theta) * 5.2f,
                                           current.z + Mathf.Sin(current.theta) * 5.2f);
                }

                if (allowReverseHere)
                {
                    ExpandDirection(
                        currIdx, current, true, ReverseSteers, reverseStepLength, distToGoal, maxSteerRad,
                        map, start2D, goal2D, distGen, stateGen,
                        activeReversePenalty, activeGearSwitchPenalty);
                }
            }

            return new HybridPathPlanResult
            {
                success = false,
                expandedNodes = expanded
            };
        }

        private int AllocateNode(NodeRecord rec)
        {
            int idx = _nodeCount++;
            _nodePool[idx] = rec;
            return idx;
        }

        private void ExpandDirection(
            int currIdx, NodeRecord current, bool reverse, float[] steers, float baseStep, float distToGoal, float maxSteerRad,
            in PlannerMapSnapshot map,
            Vector2 start2D, Vector2 goal2D, int distGen, int stateGen,
            float activeReversePenalty, float activeGearSwitchPenalty)
        {
            float currentStep = distToGoal < baseStep * 1.8f ? Mathf.Max(1.1f, distToGoal * 0.65f) : baseStep;
            float signedArc = reverse ? -currentStep : currentStep;

            for (int sIdx = 0; sIdx < steers.Length; sIdx++)
            {
                if (_nodeCount >= MaxPooledNodes - 2) return;

                float steerFraction = steers[sIdx];
                float steerAngle = steerFraction * maxSteerRad;
                if (!SimulatePrimitive(
                    map, current.x, current.z, current.theta, current.inMarginEscape,
                    signedArc, steerAngle,
                    out float nextX, out float nextZ, out float nextTheta, out bool nextInMarginEscape, out float marginPenalty))
                {
                    continue;
                }

                int stateKey = GetStateKey(map, nextX, nextZ, nextTheta, reverse);
                if (stateKey < 0) continue;

                Vector2 nextPos = new Vector2(nextX, nextZ);
                float nextGoalDist = Vector2.Distance(nextPos, goal2D);

                float heuristicBase;
                if (_passStrict)
                {
                    float laneH = SampleLaneH(map, nextX, nextZ, nextTheta, _passLaneHGen);
                    if (!float.IsNaN(laneH))
                    {
                        heuristicBase = laneH;
                    }
                    else if (TrySampleHolonomicDist(map, nextX, nextZ, distGen, out float holoH))
                    {
                        heuristicBase = holoH + 40f;
                    }
                    else if (nextInMarginEscape)
                    {
                        heuristicBase = nextGoalDist + 40f;
                    }
                    else
                    {
                        continue;
                    }
                }
                else
                {
                    if (!TrySampleHolonomicDist(map, nextX, nextZ, distGen, out heuristicBase))
                    {
                        if (!nextInMarginEscape)
                            continue;
                        heuristicBase = nextGoalDist;
                    }
                }

                bool graceActive = _passStrict && _passStartViolates && Vector2.Distance(nextPos, start2D) < 10f;
                if (EvaluateLaneRules(map, nextX, nextZ, nextTheta, reverse, _passStrict, graceActive, currentStep, out float laneCost))
                    continue;

                float cornerHugPenalty = (Mathf.Abs(steerFraction) > 0.18f)
                    ? ComputeLocalCornerPenalty(map, nextX, nextZ, nextTheta, Mathf.Abs(steerFraction))
                    : 0f;

                float effRevPenalty = activeReversePenalty;
                float effGearPenalty = activeGearSwitchPenalty;
                if (_passStrict)
                {
                    GetLane(map, nextX + Mathf.Cos(nextTheta) * midCircleOffset, nextZ + Mathf.Sin(nextTheta) * midCircleOffset,
                        out LaneCellType midType, out _, out _);
                    if (midType == LaneCellType.DeadEnd)
                    {
                        effRevPenalty = 1.6f;
                        effGearPenalty = 2.5f;
                    }
                    else if (midType == LaneCellType.Intersection)
                    {
                        effRevPenalty = 2.4f;
                        effGearPenalty = 4.5f;
                    }
                }

                float moveCost = reverse ? currentStep * effRevPenalty : currentStep;
                float gearCost = (current.isReverse != reverse) ? effGearPenalty : 0f;
                float steerCost = Math.Abs(steerFraction) * steerPenalty;
                float changeCost = (current.isReverse == reverse) ? Math.Abs(sIdx - current.steerIndex) * steerChangePenalty : 0f;

                float tentativeG = current.g + moveCost + marginPenalty + laneCost + cornerHugPenalty + gearCost + steerCost + changeCost;

                if (_stateGen[stateKey] == stateGen && tentativeG >= _stateBestG[stateKey] - 0.02f)
                    continue;

                _stateGen[stateKey] = stateGen;
                _stateBestG[stateKey] = tentativeG;

                float heuristic = Mathf.Max(heuristicBase, nextGoalDist) * heuristicWeight;

                int nextIdx = AllocateNode(new NodeRecord
                {
                    x = nextX,
                    z = nextZ,
                    theta = nextTheta,
                    isReverse = reverse,
                    inMarginEscape = nextInMarginEscape,
                    steerIndex = sIdx,
                    g = tentativeG,
                    h = heuristic,
                    parentIndex = currIdx
                });

                OpenPush((nextIdx, tentativeG + heuristic));
            }
        }

        private bool TrySampleHolonomicDist(in PlannerMapSnapshot map, float wx, float wz, int distGen, out float dist)
        {
            int cx = Mathf.FloorToInt((wx - map.worldOrigin.x) / map.coarseCellSize);
            int cy = Mathf.FloorToInt((wz - map.worldOrigin.y) / map.coarseCellSize);
            if ((uint)cx >= (uint)map.coarseWidth || (uint)cy >= (uint)map.coarseHeight)
            {
                dist = 0f;
                return false;
            }

            int idx = cx * map.coarseHeight + cy;
            if (_holonomicGen[idx] == distGen)
            {
                dist = _holonomicDist[idx];
                return true;
            }

            dist = 0f;
            return false;
        }

        private float ComputeLocalCornerPenalty(
            in PlannerMapSnapshot map, float x, float z, float theta, float steerMag)
        {
            float cosT = Mathf.Cos(theta);
            float sinT = Mathf.Sin(theta);

            if (map.obstacleDistMeters != null)
            {
                float midDist = SampleObstacleDist(map, x + cosT * midCircleOffset, z + sinT * midCircleOffset);
                float frontDist = SampleObstacleDist(map, x + cosT * frontCircleOffset, z + sinT * frontCircleOffset);
                float minD = midDist < frontDist ? midDist : frontDist;
                float safeThreshold = map.vehicleHalfWidth + 1.15f;
                if (minD >= safeThreshold) return 0f;

                float closeness = Mathf.Clamp01((safeThreshold - minD) / 0.95f);
                float sharpnessScale = Mathf.Lerp(0.45f, 1.35f, Mathf.Clamp01((steerMag - 0.18f) / 0.82f));
                return closeness * 1.25f * sharpnessScale;
            }

            float perpX = -sinT * 1.50f;
            float perpZ = cosT * 1.50f;
            float midX = x + cosT * midCircleOffset;
            float midZ = z + sinT * midCircleOffset;
            float frontX = x + cosT * frontCircleOffset;
            float frontZ = z + sinT * frontCircleOffset;

            int blockedSides = 0;
            if (!IsPointWalkable(map, midX + perpX, midZ + perpZ)) blockedSides++;
            if (!IsPointWalkable(map, midX - perpX, midZ - perpZ)) blockedSides++;
            if (!IsPointWalkable(map, frontX + perpX, frontZ + perpZ)) blockedSides++;
            if (!IsPointWalkable(map, frontX - perpX, frontZ - perpZ)) blockedSides++;

            return blockedSides * 0.40f;
        }

        private void ComputeGuidedHolonomicField(
            in PlannerMapSnapshot map, int startCx, int startCy, int goalCx, int goalCy, int gen,
            float padMeters, float slackAfterStartMeters)
        {
            _dijkHeap.Clear();

            int w = map.coarseWidth;
            int h = map.coarseHeight;
            float cs = map.coarseCellSize;
            bool[] walkable = map.coarseWalkable;

            int padCells = Mathf.CeilToInt(padMeters / cs);
            int minX = Mathf.Max(0, Mathf.Min(startCx, goalCx) - padCells);
            int maxX = Mathf.Min(w - 1, Mathf.Max(startCx, goalCx) + padCells);
            int minY = Mathf.Max(0, Mathf.Min(startCy, goalCy) - padCells);
            int maxY = Mathf.Min(h - 1, Mathf.Max(startCy, goalCy) + padCells);

            int startIdx = startCx * h + startCy;
            int goalIdx = goalCx * h + goalCy;
            _holonomicGen[goalIdx] = gen;
            _holonomicDist[goalIdx] = 0f;
            DijkPush((goalIdx, 0f));

            float diagCost = cs * Sqrt2;
            float cutoffDist = float.PositiveInfinity;

            while (_dijkHeap.Count > 0)
            {
                var curr = DijkPop();
                if (curr.d > cutoffDist)
                    break;

                int cIdx = curr.cellIdx;
                if (_holonomicGen[cIdx] == gen && curr.d > _holonomicDist[cIdx] + 0.0005f)
                    continue;

                if (cIdx == startIdx && float.IsPositiveInfinity(cutoffDist))
                    cutoffDist = curr.d + slackAfterStartMeters;

                int cx = cIdx / h;
                int cy = cIdx - cx * h;

                for (int i = 0; i < 8; i++)
                {
                    int nx = cx + DijkDx[i];
                    int ny = cy + DijkDy[i];
                    if (nx < minX || nx > maxX || ny < minY || ny > maxY) continue;

                    int nIdx = nx * h + ny;
                    if (!walkable[nIdx]) continue;

                    float nd = curr.d + (i < 4 ? cs : diagCost);
                    if (_holonomicGen[nIdx] != gen || nd < _holonomicDist[nIdx])
                    {
                        _holonomicGen[nIdx] = gen;
                        _holonomicDist[nIdx] = nd;
                        DijkPush((nIdx, nd));
                    }
                }
            }
        }

        private List<PathWaypoint> SmoothAndAnnotateCurvature(in PlannerMapSnapshot map, List<PathWaypoint> path)
        {
            if (path == null || path.Count <= 2) return path;

            var pulled = new List<PathWaypoint>(path.Count) { path[0] };
            int i = 0;

            while (i < path.Count - 1)
            {
                if (path[i].isReverse || path[i + 1].isReverse)
                {
                    pulled.Add(path[i + 1]);
                    i++;
                    continue;
                }

                int furthest = i + 1;
                Vector2 posA = new Vector2(path[i].position.x, path[i].position.z);
                Vector2 incomingDir = i > 0
                    ? (posA - new Vector2(path[i - 1].position.x, path[i - 1].position.z)).normalized
                    : Vector2.zero;

                int maxProbe = Mathf.Min(path.Count - 1, i + 45);
                for (int j = maxProbe; j > i + 1; j--)
                {
                    bool hasReverseBetween = false;
                    for (int k = i + 1; k <= j; k++)
                    {
                        if (path[k].isReverse) { hasReverseBetween = true; break; }
                    }
                    if (hasReverseBetween) continue;

                    Vector2 posB = new Vector2(path[j].position.x, path[j].position.z);
                    Vector2 chord = posB - posA;
                    if (chord.magnitude < 0.5f) continue;

                    Vector2 chordDir = chord.normalized;
                    if (incomingDir != Vector2.zero && Vector2.Angle(incomingDir, chordDir) > 10f)
                        continue;

                    if (j < path.Count - 1)
                    {
                        Vector2 outgoingDir = (new Vector2(path[j + 1].position.x, path[j + 1].position.z) - posB).normalized;
                        if (outgoingDir != Vector2.zero && Vector2.Angle(chordDir, outgoingDir) > 10f)
                            continue;
                    }

                    if (IsSegmentChassisAndLaneFree(map, posA, posB))
                    {
                        furthest = j;
                        break;
                    }
                }

                Vector2 startSeg = new Vector2(path[i].position.x, path[i].position.z);
                Vector2 endSeg = new Vector2(path[furthest].position.x, path[furthest].position.z);
                float segLen = Vector2.Distance(startSeg, endSeg);

                if (segLen > 4.5f)
                {
                    int subCount = Mathf.CeilToInt(segLen / 3.2f);
                    for (int s = 1; s <= subCount; s++)
                    {
                        Vector2 pt = Vector2.Lerp(startSeg, endSeg, (float)s / subCount);
                        pulled.Add(new PathWaypoint { position = new Vector3(pt.x, 0.15f, pt.y), isReverse = false });
                    }
                }
                else
                {
                    pulled.Add(path[furthest]);
                }

                i = furthest;
            }

            // Çarpışma ve şerit korumalı sürekli eğrilik yumuşatması
            for (int iter = 0; iter < 3; iter++)
            {
                for (int w = 1; w < pulled.Count - 1; w++)
                {
                    if (pulled[w - 1].isReverse || pulled[w].isReverse || pulled[w + 1].isReverse)
                        continue;

                    if (w < pulled.Count - 2 && pulled[w + 1].isReverse != pulled[w + 2].isReverse)
                        continue;

                    Vector3 pPrev = pulled[w - 1].position;
                    Vector3 pCurr = pulled[w].position;
                    Vector3 pNext = pulled[w + 1].position;

                    Vector2 dPrev = new Vector2(pCurr.x - pPrev.x, pCurr.z - pPrev.z);
                    Vector2 dNext = new Vector2(pNext.x - pCurr.x, pNext.z - pCurr.z);
                    if (dPrev.sqrMagnitude > 0.01f && dNext.sqrMagnitude > 0.01f && Vector2.Angle(dPrev, dNext) > 22f)
                        continue;

                    Vector3 candidate = pCurr * 0.50f + (pPrev + pNext) * 0.25f;
                    candidate.y = 0.15f;

                    Vector2 tan = new Vector2(pNext.x - pPrev.x, pNext.z - pPrev.z);
                    if (tan.sqrMagnitude < 0.01f) continue;

                    float heading = Mathf.Atan2(tan.y, tan.x);
                    if (!IsChassisValid(map, candidate.x, candidate.z, heading))
                        continue;

                    if (_passStrict)
                    {
                        if (EvaluateLaneRules(map, candidate.x, candidate.z, heading, false, true, false, 1f, out _))
                            continue;

                        if (SegmentMidpointViolatesLane(map, pPrev, candidate) || SegmentMidpointViolatesLane(map, candidate, pNext))
                            continue;
                    }

                    if (map.obstacleDistMeters != null)
                    {
                        float oldDist = SampleObstacleDist(map, pCurr.x, pCurr.z);
                        float newDist = SampleObstacleDist(map, candidate.x, candidate.z);
                        if (newDist < map.vehicleHalfWidth + 0.45f && newDist < oldDist)
                            continue;
                    }

                    PathWaypoint wp = pulled[w];
                    wp.position = candidate;
                    pulled[w] = wp;
                }
            }

            // Dar saç tokası U dönüşlerini kavşak içinde geniş "anahtar deliği" yayına dönüştür
            pulled = ReshapeUTurnsAsKeyhole(map, pulled);

            for (int w = 1; w < pulled.Count - 1; w++)
            {
                Vector2 pPrev = new Vector2(pulled[w - 1].position.x, pulled[w - 1].position.z);
                Vector2 pCurr = new Vector2(pulled[w].position.x, pulled[w].position.z);
                Vector2 pNext = new Vector2(pulled[w + 1].position.x, pulled[w + 1].position.z);

                Vector2 d1 = pCurr - pPrev;
                Vector2 d2 = pNext - pCurr;
                if (d1.sqrMagnitude > 0.001f && d2.sqrMagnitude > 0.001f)
                {
                    PathWaypoint wp = pulled[w];
                    wp.curvatureDeg = Vector2.Angle(d1.normalized, d2.normalized);
                    pulled[w] = wp;
                }
            }

            return pulled;
        }

        // =====================================================================
        // KAVŞAK U DÖNÜŞÜ: Global "Anahtar Deliği" (Keyhole) + 3-Hamleli Dönüş
        // 4-yol ve T-kavşaklarda C2 yumuşak geniş yay üretir; fiziksel alan
        // ileri tek yaya yetmezse çarpışmasız 3-hamleli (ileri-geri-ileri) dönüş kurar.
        // =====================================================================
        private const float UTurnAnchorDist = 6.0f;
        private const float UTurnSampleStep = 0.7f;
        private static readonly float[] UTurnRadii = { 5.0f, 4.6f, 4.2f, 3.85f };
        private static readonly float[] UTurnCenterOffsets = { 0f, 1.5f, -1.5f, 2.7f, -2.7f };
        private readonly List<Vector2> _keyholeSamples = new List<Vector2>(160);
        private readonly List<PathWaypoint> _threePointSamples = new List<PathWaypoint>(160);

        private static Vector2 WpXZ(List<PathWaypoint> p, int i)
        {
            return new Vector2(p[i].position.x, p[i].position.z);
        }

        // C2 sürekli (eğrilik sıçramasız) quintic geçiş
        private static float SmoothC2(float t)
        {
            t = Mathf.Clamp01(t);
            return t * t * t * (t * (t * 6f - 15f) + 10f);
        }

        private List<PathWaypoint> ReshapeUTurnsAsKeyhole(in PlannerMapSnapshot map, List<PathWaypoint> path)
        {
            if (path == null || path.Count < 4) return path;

            int searchFrom = 1;
            for (int guard = 0; guard < 6; guard++)
            {
                if (!TryFindHairpin(path, searchFrom, out int iSeg, out int jSeg))
                    break;

                if (TryBuildKeyhole(map, path, iSeg, jSeg, out List<PathWaypoint> reshaped, out int resumeIdx) ||
                    TryBuildThreePointUTurn(map, path, iSeg, jSeg, out reshaped, out resumeIdx))
                {
                    path = reshaped;
                    searchFrom = resumeIdx;
                }
                else
                {
                    searchFrom = jSeg + 1;
                }

                if (searchFrom >= path.Count - 2) break;
            }
            return path;
        }

        // Kısa yay boyu (<36 m) içinde yönü >=140° tersine dönen ileri vites bölümünü bulur
        private static bool TryFindHairpin(List<PathWaypoint> path, int from, out int iSeg, out int jSeg)
        {
            iSeg = -1;
            jSeg = -1;
            int n = path.Count;

            for (int j = Mathf.Max(1, from); j < n - 1; j++)
            {
                if (path[j].isReverse || path[j + 1].isReverse) continue;
                Vector2 dj = WpXZ(path, j + 1) - WpXZ(path, j);
                if (dj.sqrMagnitude < 0.0001f) continue;

                float arc = 0f;
                for (int i = j - 1; i >= Mathf.Max(0, from - 1); i--)
                {
                    if (path[i].isReverse || path[i + 1].isReverse) break;
                    if (i + 1 < j) arc += Vector2.Distance(WpXZ(path, i + 1), WpXZ(path, i + 2));
                    if (arc > 36f) break;

                    Vector2 di = WpXZ(path, i + 1) - WpXZ(path, i);
                    if (di.sqrMagnitude < 0.0001f) continue;

                    if (Vector2.Angle(di, dj) >= 140f)
                    {
                        iSeg = i;
                        jSeg = j;
                        return true;
                    }
                }
            }
            return false;
        }

        private static bool ExtractUTurnFrame(
            List<PathWaypoint> path, int iSeg, int jSeg,
            out int a, out int ex, out Vector2 p0, out Vector2 d0, out Vector2 toward, out float w)
        {
            a = iSeg;
            ex = jSeg + 1;
            p0 = Vector2.zero;
            d0 = Vector2.right;
            toward = Vector2.up;
            w = 0f;
            int n = path.Count;

            float back = 0f;
            while (a > 0 && back < UTurnAnchorDist && !path[a - 1].isReverse && !path[a].isReverse)
            {
                back += Vector2.Distance(WpXZ(path, a - 1), WpXZ(path, a));
                a--;
            }

            p0 = WpXZ(path, a);
            d0 = WpXZ(path, a + 1) - p0;
            if (d0.sqrMagnitude < 0.01f) d0 = WpXZ(path, iSeg + 1) - WpXZ(path, iSeg);
            if (d0.sqrMagnitude < 0.0001f) return false;
            d0.Normalize();

            float fwd = 0f;
            while (ex < n - 1 && fwd < UTurnAnchorDist && !path[ex + 1].isReverse)
            {
                fwd += Vector2.Distance(WpXZ(path, ex), WpXZ(path, ex + 1));
                ex++;
            }

            Vector2 d1 = WpXZ(path, ex) - WpXZ(path, jSeg + 1);
            if (d1.sqrMagnitude < 0.25f) d1 = WpXZ(path, jSeg + 1) - WpXZ(path, jSeg);
            if (d1.sqrMagnitude < 0.0001f) return false;
            d1.Normalize();

            if (Vector2.Angle(d0, -d1) > 35f) return false;

            Vector2 right = new Vector2(d0.y, -d0.x);
            float latExit = Vector2.Dot(WpXZ(path, ex) - p0, right);
            toward = latExit < 0f ? -right : right;
            w = Mathf.Abs(latExit);
            return w >= 2.0f && w <= 14.0f;
        }

        private bool TryBuildKeyhole(
            in PlannerMapSnapshot map, List<PathWaypoint> path, int iSeg, int jSeg,
            out List<PathWaypoint> result, out int resumeIdx)
        {
            result = null;
            resumeIdx = jSeg + 1;
            int n = path.Count;

            if (!ExtractUTurnFrame(path, iSeg, jSeg, out int a, out _, out Vector2 p0, out Vector2 d0, out Vector2 toward, out float w))
                return false;

            for (int r = 0; r < UTurnRadii.Length; r++)
            {
                float radius = Mathf.Max(UTurnRadii[r], w * 0.5f);

                for (int cIdx = 0; cIdx < UTurnCenterOffsets.Length; cIdx++)
                {
                    float cx = w * 0.5f + UTurnCenterOffsets[cIdx];
                    float entryLat = cx - radius;
                    float exitLat = cx + radius;
                    float maxBulge = Mathf.Max(Mathf.Abs(entryLat), Mathf.Abs(exitLat - w));
                    float shiftLen = maxBulge > 0.05f
                        ? Mathf.Clamp(Mathf.Sqrt(7.5f * maxBulge * radius), 3.0f, 7.5f)
                        : 3.0f;

                    for (float depth = 2.5f; depth <= 30.0f; depth += 0.5f)
                    {
                        float entryShift = Mathf.Min(depth, shiftLen);

                        int b = -1;
                        float arcB = 0f;
                        for (int k = jSeg + 1; k < n; k++)
                        {
                            if (path[k].isReverse) break;
                            if (k > jSeg + 1) arcB += Vector2.Distance(WpXZ(path, k - 1), WpXZ(path, k));
                            if (arcB > 36f) break;

                            float yk = Vector2.Dot(WpXZ(path, k) - p0, d0);
                            if (yk <= depth - shiftLen - 0.3f)
                            {
                                b = k;
                                break;
                            }
                        }
                        if (b < 0 && !path[n - 1].isReverse)
                        {
                            float yLast = Vector2.Dot(WpXZ(path, n - 1) - p0, d0);
                            if (yLast < depth - 1.0f) b = n - 1;
                        }
                        if (b < 0) continue;

                        Vector2 pb = WpXZ(path, b);
                        float yb = Vector2.Dot(pb - p0, d0);
                        float ab = Vector2.Dot(pb - p0, toward);

                        if (!SampleAndValidateKeyhole(map, p0, d0, toward, cx, radius, entryLat, exitLat, entryShift, shiftLen, depth, yb, ab, pb))
                            continue;

                        result = new List<PathWaypoint>(a + 1 + _keyholeSamples.Count + (n - b));
                        for (int k = 0; k <= a; k++)
                            result.Add(path[k]);
                        for (int s = 0; s < _keyholeSamples.Count; s++)
                        {
                            Vector2 q = _keyholeSamples[s];
                            result.Add(new PathWaypoint { position = new Vector3(q.x, 0.15f, q.y), isReverse = false });
                        }
                        resumeIdx = result.Count;
                        for (int k = b; k < n; k++)
                            result.Add(path[k]);
                        return true;
                    }
                }
            }

            return false;
        }

        private bool SampleAndValidateKeyhole(
            in PlannerMapSnapshot map, Vector2 p0, Vector2 d0, Vector2 toward,
            float cx, float radius, float entryLat, float exitLat, float entryShift, float shiftLen,
            float depth, float yb, float ab, Vector2 pb)
        {
            _keyholeSamples.Clear();

            // 1) Giriş: düz yaklaşma + C2 yumuşak açılma
            int entryCount = Mathf.Max(2, Mathf.CeilToInt(depth / UTurnSampleStep));
            float safeEntryShift = Mathf.Max(0.5f, entryShift);
            for (int s = 1; s <= entryCount; s++)
            {
                float y = depth * s / entryCount;
                float lat = entryLat * SmoothC2((y - (depth - safeEntryShift)) / safeEntryShift);
                _keyholeSamples.Add(p0 + toward * lat + d0 * y);
            }

            // 2) Geniş yarım daire
            int arcCount = Mathf.Max(8, Mathf.CeilToInt(Mathf.PI * radius / UTurnSampleStep));
            for (int s = 1; s <= arcCount; s++)
            {
                float th = Mathf.PI * (1f - (float)s / arcCount);
                float lat = cx + radius * Mathf.Cos(th);
                float y = depth + radius * Mathf.Sin(th);
                _keyholeSamples.Add(p0 + toward * lat + d0 * y);
            }

            // 3) Çıkış: karşı şeride C2 yumuşak oturma
            float exitSpan = depth - yb;
            if (exitSpan < 0.5f) return false;
            float safeExitShift = Mathf.Max(0.5f, Mathf.Min(exitSpan, shiftLen));
            int exitCount = Mathf.Max(2, Mathf.CeilToInt(exitSpan / UTurnSampleStep));
            for (int s = 1; s < exitCount; s++)
            {
                float y = depth - exitSpan * s / exitCount;
                float lat = Mathf.Lerp(exitLat, ab, SmoothC2((depth - y) / safeExitShift));
                _keyholeSamples.Add(p0 + toward * lat + d0 * y);
            }

            Vector2 prev = p0;
            for (int s = 0; s < _keyholeSamples.Count; s++)
            {
                Vector2 q = _keyholeSamples[s];
                Vector2 diff = q - prev;
                if (diff.sqrMagnitude < 0.0001f) continue;
                float heading = Mathf.Atan2(diff.y, diff.x);

                if (!IsPointWalkable(map, q.x, q.y) || !IsChassisValid(map, q.x, q.y, heading))
                    return false;

                prev = q;
            }

            Vector2 joinDiff = pb - prev;
            if (joinDiff.sqrMagnitude > 0.0001f &&
                !IsChassisValid(map, pb.x, pb.y, Mathf.Atan2(joinDiff.y, joinDiff.x)))
                return false;

            return true;
        }

        // Dar T-kavşak veya çıkmaz sokaklarda tek ileri yay sığmazsa temiz 3-hamleli (ileri-geri-ileri) U dönüşü
        private bool TryBuildThreePointUTurn(
            in PlannerMapSnapshot map, List<PathWaypoint> path, int iSeg, int jSeg,
            out List<PathWaypoint> result, out int resumeIdx)
        {
            result = null;
            resumeIdx = jSeg + 1;
            int n = path.Count;

            if (!ExtractUTurnFrame(path, iSeg, jSeg, out int a, out _, out Vector2 p0, out Vector2 d0, out Vector2 toward, out float w))
                return false;

            float theta0 = Mathf.Atan2(d0.y, d0.x);
            // toward yönü sol mu sağ mı? (d0 x toward)
            float cross = d0.x * toward.y - d0.y * toward.x;
            float turnSign = cross >= 0f ? 1f : -1f; // +1 = CCW (sol), -1 = CW (sağ)

            float[] entryDepths = { 2.0f, 3.5f, 5.0f, 6.5f, 8.0f };
            float[] leg1Degs = { 80f, 70f, 92f };
            const float rFwd = 4.2f;
            const float rRev = 4.0f;

            for (int di = 0; di < entryDepths.Length; di++)
            {
                float dStart = entryDepths[di];
                for (int ai = 0; ai < leg1Degs.Length; ai++)
                {
                    float ang1Rad = leg1Degs[ai] * Mathf.Deg2Rad;
                    float ang2Rad = Mathf.Clamp((155f - leg1Degs[ai]) * Mathf.Deg2Rad, 45f * Mathf.Deg2Rad, 85f * Mathf.Deg2Rad);

                    _threePointSamples.Clear();
                    bool valid = true;

                    // Ayak 1a: Düz yaklaşma
                    Vector2 cur = p0;
                    float curTheta = theta0;
                    int straightSteps = Mathf.Max(1, Mathf.CeilToInt(dStart / UTurnSampleStep));
                    for (int s = 1; s <= straightSteps; s++)
                    {
                        cur = p0 + d0 * (dStart * s / straightSteps);
                        if (!IsPointWalkable(map, cur.x, cur.y) || !IsChassisValid(map, cur.x, cur.y, curTheta))
                        {
                            valid = false;
                            break;
                        }
                        _threePointSamples.Add(new PathWaypoint { position = new Vector3(cur.x, 0.15f, cur.y), isReverse = false });
                    }
                    if (!valid) continue;

                    // Ayak 1b: İleri-sol (toward) yayı
                    float arc1Len = rFwd * ang1Rad;
                    int arc1Steps = Mathf.Max(4, Mathf.CeilToInt(arc1Len / UTurnSampleStep));
                    float ds1 = arc1Len / arc1Steps;
                    float dth1 = turnSign * ang1Rad / arc1Steps;
                    for (int s = 0; s < arc1Steps; s++)
                    {
                        curTheta += dth1 * 0.5f;
                        cur += new Vector2(Mathf.Cos(curTheta), Mathf.Sin(curTheta)) * ds1;
                        curTheta += dth1 * 0.5f;
                        if (!IsPointWalkable(map, cur.x, cur.y) || !IsChassisValid(map, cur.x, cur.y, curTheta))
                        {
                            valid = false;
                            break;
                        }
                        _threePointSamples.Add(new PathWaypoint { position = new Vector3(cur.x, 0.15f, cur.y), isReverse = false });
                    }
                    if (!valid) continue;

                    // Ayak 2: Geri-sağ yayı (araç geri giderken burnu aynı turnSign yönünde dönmeye devam eder)
                    float arc2Len = rRev * ang2Rad;
                    int arc2Steps = Mathf.Max(4, Mathf.CeilToInt(arc2Len / UTurnSampleStep));
                    float ds2 = arc2Len / arc2Steps;
                    float dth2 = turnSign * ang2Rad / arc2Steps;
                    for (int s = 0; s < arc2Steps; s++)
                    {
                        curTheta += dth2 * 0.5f;
                        cur -= new Vector2(Mathf.Cos(curTheta), Mathf.Sin(curTheta)) * ds2;
                        curTheta += dth2 * 0.5f;
                        if (!IsPointWalkable(map, cur.x, cur.y) || !IsChassisValid(map, cur.x, cur.y, curTheta))
                        {
                            valid = false;
                            break;
                        }
                        _threePointSamples.Add(new PathWaypoint { position = new Vector3(cur.x, 0.15f, cur.y), isReverse = true });
                    }
                    if (!valid) continue;

                    // Ayak 3: Karşı şerit üzerinde ileri çıkış bağlama noktası (b)
                    float curY = Vector2.Dot(cur - p0, d0);
                    int b = -1;
                    for (int k = jSeg + 1; k < n; k++)
                    {
                        if (path[k].isReverse) break;
                        float yk = Vector2.Dot(WpXZ(path, k) - p0, d0);
                        if (yk <= curY - 4.0f)
                        {
                            b = k;
                            break;
                        }
                    }
                    if (b < 0 && !path[n - 1].isReverse)
                        b = n - 1;
                    if (b < 0) continue;

                    Vector2 pb = WpXZ(path, b);
                    Vector2 outTan = -d0;
                    float distOut = Vector2.Distance(cur, pb);
                    if (distOut < 2.0f || distOut > 18.0f) continue;

                    Vector2 c1 = cur + new Vector2(Mathf.Cos(curTheta), Mathf.Sin(curTheta)) * (distOut * 0.38f);
                    Vector2 c2 = pb - outTan * (distOut * 0.38f);
                    int exitSteps = Mathf.Max(4, Mathf.CeilToInt(distOut / UTurnSampleStep));
                    Vector2 prevPt = cur;
                    for (int s = 1; s < exitSteps; s++)
                    {
                        float t = (float)s / exitSteps;
                        float u = 1f - t;
                        Vector2 q = u * u * u * cur + 3f * u * u * t * c1 + 3f * u * t * t * c2 + t * t * t * pb;
                        Vector2 diff = q - prevPt;
                        float hdg = diff.sqrMagnitude > 0.0001f ? Mathf.Atan2(diff.y, diff.x) : curTheta;
                        if (!IsPointWalkable(map, q.x, q.y) || !IsChassisValid(map, q.x, q.y, hdg))
                        {
                            valid = false;
                            break;
                        }
                        _threePointSamples.Add(new PathWaypoint { position = new Vector3(q.x, 0.15f, q.y), isReverse = false });
                        prevPt = q;
                    }
                    if (!valid) continue;

                    result = new List<PathWaypoint>(a + 1 + _threePointSamples.Count + (n - b));
                    for (int k = 0; k <= a; k++)
                        result.Add(path[k]);
                    for (int s = 0; s < _threePointSamples.Count; s++)
                        result.Add(_threePointSamples[s]);
                    resumeIdx = result.Count;
                    for (int k = b; k < n; k++)
                        result.Add(path[k]);
                    return true;
                }
            }

            return false;
        }

        private static bool SegmentMidpointViolatesLane(in PlannerMapSnapshot map, Vector3 a, Vector3 b)
        {
            float dx = b.x - a.x;
            float dz = b.z - a.z;
            if (dx * dx + dz * dz < 0.0001f) return false;

            float segDeg = Mathf.Atan2(dz, dx) * Mathf.Rad2Deg;
            GetLane(map, (a.x + b.x) * 0.5f, (a.z + b.z) * 0.5f, out LaneCellType lt, out float lh, out _);
            if (lt == LaneCellType.Lane && !float.IsNaN(lh))
                return Mathf.Abs(Mathf.DeltaAngle(segDeg, lh * Mathf.Rad2Deg)) > 80f;
            return false;
        }

        private bool IsSegmentChassisAndLaneFree(in PlannerMapSnapshot map, Vector2 a, Vector2 b)
        {
            Vector2 diff = b - a;
            float dist = diff.magnitude;
            if (dist < 0.01f) return true;

            float heading = Mathf.Atan2(diff.y, diff.x);
            int checks = Mathf.Max(2, Mathf.CeilToInt(dist / Mathf.Max(0.4f, map.cellSize * 1.5f)));

            for (int c = 1; c <= checks; c++)
            {
                Vector2 pt = Vector2.Lerp(a, b, (float)c / checks);
                if (!IsChassisValid(map, pt.x, pt.y, heading))
                    return false;

                if (_passStrict && (c & 1) == 0)
                {
                    if (EvaluateLaneRules(map, pt.x, pt.y, heading, false, true, false, map.cellSize, out _))
                        return false;
                }
            }
            return true;
        }

        private bool TryAnalyticOrDirectShootToGoal(
            in PlannerMapSnapshot map, Vector2 startPos, float currentTheta, Vector2 goalPos,
            float maxSteerRad, out List<PathWaypoint> segment)
        {
            segment = null;
            Vector2 toGoal = goalPos - startPos;
            float dist = toGoal.magnitude;
            if (dist < 1.5f || dist > 180f) return false;

            float goalAngle = Mathf.Atan2(toGoal.y, toGoal.x);
            float angleDiffDeg = Mathf.DeltaAngle(currentTheta * Mathf.Rad2Deg, goalAngle * Mathf.Rad2Deg);
            float absAngleDeg = Mathf.Abs(angleDiffDeg);

            // 1. Düz hat atışı
            if (absAngleDeg <= 9.5f)
            {
                bool headingOk = !_passStrict || !_passHasGoalHeading ||
                                 Mathf.Abs(Mathf.DeltaAngle(goalAngle * Mathf.Rad2Deg, _passGoalHeading * Mathf.Rad2Deg)) <= 35f;

                if (headingOk && IsSegmentChassisAndLaneFree(map, startPos, goalPos))
                {
                    segment = new List<PathWaypoint>();
                    int waypointCount = Mathf.Max(1, Mathf.CeilToInt(dist / 3.5f));
                    for (int i = 1; i <= waypointCount; i++)
                    {
                        Vector2 pt = Vector2.Lerp(startPos, goalPos, (float)i / waypointCount);
                        segment.Add(new PathWaypoint { position = new Vector3(pt.x, 0.15f, pt.y), isReverse = false });
                    }
                    return true;
                }
            }

            // 2. Yakın mesafede kinematik uyumlu dairesel yay
            if (dist <= 24.0f && absAngleDeg <= 55f)
            {
                float alphaRad = angleDiffDeg * Mathf.Deg2Rad;
                float sinAlpha = Mathf.Sin(alphaRad);
                if (Mathf.Abs(sinAlpha) > 0.02f)
                {
                    float kappa = (2f * sinAlpha) / dist;
                    float maxKappa = Mathf.Tan(maxSteerRad * 0.92f) / wheelbase;
                    if (Mathf.Abs(kappa) <= maxKappa)
                    {
                        float arcLength = Mathf.Abs(2f * alphaRad / kappa);
                        int steps = Mathf.Max(4, Mathf.CeilToInt(arcLength / 1.4f));
                        float ds = arcLength / steps;

                        var arcPts = new List<PathWaypoint>(steps);
                        float x = startPos.x;
                        float z = startPos.y;
                        float th = currentTheta;
                        bool validArc = true;

                        for (int s = 1; s <= steps; s++)
                        {
                            float midTh = th + 0.5f * kappa * ds;
                            x += ds * Mathf.Cos(midTh);
                            z += ds * Mathf.Sin(midTh);
                            th = NormalizeAngle(th + kappa * ds);

                            if (!IsChassisValid(map, x, z, th))
                            {
                                validArc = false;
                                break;
                            }

                            if (_passStrict && EvaluateLaneRules(map, x, z, th, false, true, false, ds, out _))
                            {
                                validArc = false;
                                break;
                            }

                            arcPts.Add(new PathWaypoint { position = new Vector3(x, 0.15f, z), isReverse = false });
                        }

                        if (validArc && arcPts.Count > 0)
                        {
                            bool endHeadingOk = !_passStrict || !_passHasGoalHeading ||
                                                Mathf.Abs(Mathf.DeltaAngle(th * Mathf.Rad2Deg, _passGoalHeading * Mathf.Rad2Deg)) <= 35f;
                            if (endHeadingOk)
                            {
                                PathWaypoint last = arcPts[arcPts.Count - 1];
                                last.position = new Vector3(goalPos.x, 0.15f, goalPos.y);
                                arcPts[arcPts.Count - 1] = last;
                                segment = arcPts;
                                return true;
                            }
                        }
                    }
                }
            }

            return false;
        }

        private bool SimulatePrimitive(
            in PlannerMapSnapshot map,
            float startX, float startZ, float startTheta, bool startInMarginEscape,
            float signedArcLength, float steerRad,
            out float endX, out float endZ, out float endTheta, out bool endInMarginEscape, out float marginPenalty)
        {
            const int subSteps = 3;
            float ds = signedArcLength / subSteps;
            float dTheta = (ds / wheelbase) * Mathf.Tan(steerRad);

            float x = startX;
            float z = startZ;
            float theta = startTheta;
            marginPenalty = 0f;

            if (!startInMarginEscape)
            {
                for (int i = 0; i < subSteps; i++)
                {
                    float midTheta = theta + 0.5f * dTheta;
                    x += ds * Mathf.Cos(midTheta);
                    z += ds * Mathf.Sin(midTheta);
                    theta = NormalizeAngle(theta + dTheta);

                    if (!IsChassisValid(map, x, z, theta))
                    {
                        endX = x;
                        endZ = z;
                        endTheta = theta;
                        endInMarginEscape = false;
                        return false;
                    }
                }

                endX = x;
                endZ = z;
                endTheta = theta;
                endInMarginEscape = false;
                return true;
            }

            float minPhysicalClearance = Mathf.Max(0.45f, map.vehicleHalfWidth * 0.85f);
            float startMinClear = SampleMinChassisObstacleDist(map, startX, startZ, startTheta);

            for (int i = 0; i < subSteps; i++)
            {
                float midTheta = theta + 0.5f * dTheta;
                x += ds * Mathf.Cos(midTheta);
                z += ds * Mathf.Sin(midTheta);
                theta = NormalizeAngle(theta + dTheta);

                if (!IsChassisFreeOfPhysicalObstacle(map, x, z, theta, minPhysicalClearance, out float stepMinClear))
                {
                    endX = x;
                    endZ = z;
                    endTheta = theta;
                    endInMarginEscape = true;
                    return false;
                }

                if (stepMinClear < startMinClear - 0.08f && stepMinClear < map.vehicleHalfWidth + 0.15f)
                {
                    endX = x;
                    endZ = z;
                    endTheta = theta;
                    endInMarginEscape = true;
                    return false;
                }

                if (!IsChassisValid(map, x, z, theta))
                    marginPenalty += 2.2f;
            }

            endX = x;
            endZ = z;
            endTheta = theta;
            endInMarginEscape = !IsChassisValid(map, x, z, theta);
            return true;
        }

        private bool IsChassisFreeOfPhysicalObstacle(
            in PlannerMapSnapshot map, float x, float z, float theta, float minObsDist, out float observedMinDist)
        {
            float cosT = Mathf.Cos(theta);
            float sinT = Mathf.Sin(theta);

            float rx = x + cosT * rearCircleOffset;
            float rz = z + sinT * rearCircleOffset;
            float mx = x + cosT * midCircleOffset;
            float mz = z + sinT * midCircleOffset;
            float fx = x + cosT * frontCircleOffset;
            float fz = z + sinT * frontCircleOffset;

            if (map.obstacleDistMeters != null)
            {
                float dR = SampleObstacleDist(map, rx, rz);
                float dM = SampleObstacleDist(map, mx, mz);
                float dF = SampleObstacleDist(map, fx, fz);
                observedMinDist = Mathf.Min(dR, Mathf.Min(dM, dF));
                return observedMinDist >= minObsDist;
            }

            if (map.cellStates != null)
            {
                bool ok = GetCellState(map, rx, rz) != 1 && GetCellState(map, mx, mz) != 1 && GetCellState(map, fx, fz) != 1;
                observedMinDist = ok ? minObsDist : 0f;
                return ok;
            }

            bool walk = IsChassisValid(map, x, z, theta);
            observedMinDist = walk ? minObsDist + 0.5f : 0f;
            return walk;
        }

        private float SampleMinChassisObstacleDist(in PlannerMapSnapshot map, float x, float z, float theta)
        {
            if (map.obstacleDistMeters == null) return map.vehicleHalfWidth;
            float cosT = Mathf.Cos(theta);
            float sinT = Mathf.Sin(theta);
            float dR = SampleObstacleDist(map, x + cosT * rearCircleOffset, z + sinT * rearCircleOffset);
            float dM = SampleObstacleDist(map, x + cosT * midCircleOffset, z + sinT * midCircleOffset);
            float dF = SampleObstacleDist(map, x + cosT * frontCircleOffset, z + sinT * frontCircleOffset);
            return Mathf.Min(dR, Mathf.Min(dM, dF));
        }

        private bool IsChassisValid(in PlannerMapSnapshot map, float x, float z, float theta)
        {
            float cosT = Mathf.Cos(theta);
            float sinT = Mathf.Sin(theta);

            return IsPointWalkable(map, x + cosT * rearCircleOffset, z + sinT * rearCircleOffset) &&
                   IsPointWalkable(map, x + cosT * midCircleOffset, z + sinT * midCircleOffset) &&
                   IsPointWalkable(map, x + cosT * frontCircleOffset, z + sinT * frontCircleOffset);
        }

        private static bool IsInsideMap(in PlannerMapSnapshot map, float wx, float wz)
        {
            int gx = Mathf.FloorToInt((wx - map.worldOrigin.x) / map.cellSize);
            int gy = Mathf.FloorToInt((wz - map.worldOrigin.y) / map.cellSize);
            return (uint)gx < (uint)map.width && (uint)gy < (uint)map.height;
        }

        private static bool IsPointWalkable(in PlannerMapSnapshot map, float wx, float wz)
        {
            int gx = Mathf.FloorToInt((wx - map.worldOrigin.x) / map.cellSize);
            int gy = Mathf.FloorToInt((wz - map.worldOrigin.y) / map.cellSize);
            if ((uint)gx >= (uint)map.width || (uint)gy >= (uint)map.height) return false;
            return map.walkableFlat[gx * map.height + gy];
        }

        private static byte GetCellState(in PlannerMapSnapshot map, float wx, float wz)
        {
            int gx = Mathf.FloorToInt((wx - map.worldOrigin.x) / map.cellSize);
            int gy = Mathf.FloorToInt((wz - map.worldOrigin.y) / map.cellSize);
            if ((uint)gx >= (uint)map.width || (uint)gy >= (uint)map.height) return 1;
            return map.cellStates[gx * map.height + gy];
        }

        private static float SampleObstacleDist(in PlannerMapSnapshot map, float wx, float wz)
        {
            int gx = Mathf.FloorToInt((wx - map.worldOrigin.x) / map.cellSize);
            int gy = Mathf.FloorToInt((wz - map.worldOrigin.y) / map.cellSize);
            if ((uint)gx >= (uint)map.width || (uint)gy >= (uint)map.height) return 0f;
            return map.obstacleDistMeters[gx * map.height + gy];
        }

        private static bool TryFindNearestWalkablePoint(in PlannerMapSnapshot map, Vector2 pos, float maxRadiusMeters, out Vector2 bestWorld)
        {
            bestWorld = pos;
            int cGx = Mathf.FloorToInt((pos.x - map.worldOrigin.x) / map.cellSize);
            int cGy = Mathf.FloorToInt((pos.y - map.worldOrigin.y) / map.cellSize);
            int rCells = Mathf.CeilToInt(maxRadiusMeters / map.cellSize);
            float maxDistSq = maxRadiusMeters * maxRadiusMeters;

            float bestScore = float.PositiveInfinity;
            bool found = false;

            for (int dx = -rCells; dx <= rCells; dx++)
            {
                int gx = cGx + dx;
                if ((uint)gx >= (uint)map.width) continue;
                int col = gx * map.height;
                float wx = map.worldOrigin.x + (gx + 0.5f) * map.cellSize;

                for (int dy = -rCells; dy <= rCells; dy++)
                {
                    int gy = cGy + dy;
                    if ((uint)gy >= (uint)map.height) continue;
                    if (!map.walkableFlat[col + gy]) continue;

                    float wz = map.worldOrigin.y + (gy + 0.5f) * map.cellSize;
                    float dSq = (wx - pos.x) * (wx - pos.x) + (wz - pos.y) * (wz - pos.y);
                    if (dSq > maxDistSq) continue;

                    float clearanceBonus = map.obstacleDistMeters != null ? Mathf.Min(0.5f, map.obstacleDistMeters[col + gy] * 0.1f) : 0f;
                    float score = Mathf.Sqrt(dSq) - clearanceBonus;
                    if (score < bestScore)
                    {
                        bestScore = score;
                        bestWorld = new Vector2(wx, wz);
                        found = true;
                    }
                }
            }

            return found;
        }

        private int GetStateKey(in PlannerMapSnapshot map, float x, float z, float theta, bool isReverse)
        {
            int sx = Mathf.FloorToInt((x - map.worldOrigin.x) / _stateCellSize);
            int sy = Mathf.FloorToInt((z - map.worldOrigin.y) / _stateCellSize);
            if ((uint)sx >= (uint)_stateGridW || (uint)sy >= (uint)_stateGridH) return -1;

            float deg = theta * Mathf.Rad2Deg;
            if (deg < 0f) deg += 360f;
            int bin = Mathf.FloorToInt(deg * (HeadingBins / 360f)) % HeadingBins;
            int dirBit = isReverse ? 1 : 0;

            return (((sx * _stateGridH) + sy) * HeadingBins + bin) * 2 + dirBit;
        }

        private static float NormalizeAngle(float rad)
        {
            while (rad > Mathf.PI) rad -= 2f * Mathf.PI;
            while (rad < -Mathf.PI) rad += 2f * Mathf.PI;
            return rad;
        }

        private static float ComputeTotalLength(List<PathWaypoint> path)
        {
            float total = 0f;
            for (int i = 1; i < path.Count; i++)
                total += Vector3.Distance(path[i - 1].position, path[i].position);
            return total;
        }

        private List<PathWaypoint> ReconstructWorldPath(int endIdx, Vector3 exactGoal)
        {
            var path = new List<PathWaypoint>(64);
            for (int idx = endIdx; idx >= 0; idx = _nodePool[idx].parentIndex)
                path.Add(new PathWaypoint { position = new Vector3(_nodePool[idx].x, 0.15f, _nodePool[idx].z), isReverse = _nodePool[idx].isReverse });
            path.Reverse();

            float dx = exactGoal.x - _nodePool[endIdx].x;
            float dz = exactGoal.z - _nodePool[endIdx].z;
            if (dx * dx + dz * dz > 0.64f)
                path.Add(new PathWaypoint { position = new Vector3(exactGoal.x, 0.15f, exactGoal.z), isReverse = false });

            return path;
        }

        private List<PathWaypoint> ReconstructWorldPathWithTail(int endIdx, List<PathWaypoint> tail)
        {
            var path = new List<PathWaypoint>(64 + tail.Count);
            for (int idx = endIdx; idx >= 0; idx = _nodePool[idx].parentIndex)
                path.Add(new PathWaypoint { position = new Vector3(_nodePool[idx].x, 0.15f, _nodePool[idx].z), isReverse = _nodePool[idx].isReverse });
            path.Reverse();
            path.AddRange(tail);
            return path;
        }

        private void OpenPush((int nodeIdx, float f) item)
        {
            _openHeap.Add(item);
            int i = _openHeap.Count - 1;
            while (i > 0)
            {
                int p = (i - 1) >> 1;
                if (_openHeap[i].f >= _openHeap[p].f) break;
                (_openHeap[i], _openHeap[p]) = (_openHeap[p], _openHeap[i]);
                i = p;
            }
        }

        private (int nodeIdx, float f) OpenPop()
        {
            var root = _openHeap[0];
            int last = _openHeap.Count - 1;
            _openHeap[0] = _openHeap[last];
            _openHeap.RemoveAt(last);
            int i = 0;
            int count = _openHeap.Count;
            while (true)
            {
                int l = (i << 1) + 1;
                if (l >= count) break;
                int r = l + 1;
                int s = (r < count && _openHeap[r].f < _openHeap[l].f) ? r : l;
                if (_openHeap[i].f <= _openHeap[s].f) break;
                (_openHeap[i], _openHeap[s]) = (_openHeap[s], _openHeap[i]);
                i = s;
            }
            return root;
        }

        private void DijkPush((int cellIdx, float d) item)
        {
            _dijkHeap.Add(item);
            int i = _dijkHeap.Count - 1;
            while (i > 0)
            {
                int p = (i - 1) >> 1;
                if (_dijkHeap[i].d >= _dijkHeap[p].d) break;
                (_dijkHeap[i], _dijkHeap[p]) = (_dijkHeap[p], _dijkHeap[i]);
                i = p;
            }
        }

        private (int cellIdx, float d) DijkPop()
        {
            var root = _dijkHeap[0];
            int last = _dijkHeap.Count - 1;
            _dijkHeap[0] = _dijkHeap[last];
            _dijkHeap.RemoveAt(last);
            int i = 0;
            int count = _dijkHeap.Count;
            while (true)
            {
                int l = (i << 1) + 1;
                if (l >= count) break;
                int r = l + 1;
                int s = (r < count && _dijkHeap[r].d < _dijkHeap[l].d) ? r : l;
                if (_dijkHeap[i].d <= _dijkHeap[s].d) break;
                (_dijkHeap[i], _dijkHeap[s]) = (_dijkHeap[s], _dijkHeap[i]);
                i = s;
            }
            return root;
        }
    }
}

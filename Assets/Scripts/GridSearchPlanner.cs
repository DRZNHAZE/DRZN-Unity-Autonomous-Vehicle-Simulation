using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using UnityEngine;

namespace DRZN
{
    public class GridSearchPlanner
    {
        private static readonly int[] Dx = { 1, -1, 0, 0, 1, 1, -1, -1 };
        private static readonly int[] Dy = { 0, 0, 1, -1, 1, -1, 1, -1 };

        private int[] _visitedGen;
        private float[] _gScore;
        private int[] _parentCell;
        private int _generation = 1;

        private readonly List<(int idx, float f, float g)> _openHeap = new List<(int idx, float f, float g)>(8192);
        private readonly object _plannerLock = new object();

        private void EnsureBuffers(int totalCells)
        {
            if (_visitedGen == null || _visitedGen.Length != totalCells)
            {
                _visitedGen = new int[totalCells];
                _gScore = new float[totalCells];
                _parentCell = new int[totalCells];
            }
        }

        public AlgorithmBenchmarkEntry SolveGrid(
            bool[] walkableFlat,
            int width,
            int height,
            Vector2 worldOrigin,
            float cellSize,
            Vector2Int start,
            Vector2Int goal,
            bool useHeuristic,
            GridConnectivity connectivity,
            out List<PathWaypoint> outWaypoints,
            bool buildWaypoints = false,
            bool smoothPath = false,
            CancellationToken token = default)
        {
            lock (_plannerLock)
            {
                return SolveGridInternal(
                    walkableFlat, width, height, worldOrigin, cellSize,
                    start, goal, useHeuristic, connectivity,
                    out outWaypoints, buildWaypoints, smoothPath, token);
            }
        }

        private AlgorithmBenchmarkEntry SolveGridInternal(
            bool[] walkableFlat,
            int width,
            int height,
            Vector2 worldOrigin,
            float cellSize,
            Vector2Int start,
            Vector2Int goal,
            bool useHeuristic,
            GridConnectivity connectivity,
            out List<PathWaypoint> outWaypoints,
            bool buildWaypoints,
            bool smoothPath,
            CancellationToken token)
        {
            outWaypoints = null;
            string algoLabel = $"{(useHeuristic ? "2D A*" : "Dijkstra")} ({(int)connectivity}-Yön)";

            Stopwatch sw = Stopwatch.StartNew();

            if (walkableFlat == null ||
                start.x < 0 || start.x >= width || start.y < 0 || start.y >= height ||
                goal.x < 0 || goal.x >= width || goal.y < 0 || goal.y >= height)
            {
                sw.Stop();
                return new AlgorithmBenchmarkEntry
                {
                    algorithmName = algoLabel,
                    success = false,
                    computationTimeMs = sw.Elapsed.TotalMilliseconds,
                    note = "Başlangıç veya hedef harita sınırları dışında."
                };
            }

            int totalCells = width * height;
            EnsureBuffers(totalCells);
            _generation++;
            if (_generation >= int.MaxValue - 2)
            {
                System.Array.Clear(_visitedGen, 0, _visitedGen.Length);
                _generation = 1;
            }
            int gen = _generation;

            Vector2Int activeStart = start;
            Vector2Int activeGoal = goal;

            if (!walkableFlat[activeStart.x * height + activeStart.y])
            {
                if (!TryFindNearestWalkableCell(walkableFlat, width, height, activeStart, Mathf.CeilToInt(4.0f / cellSize), out activeStart))
                {
                    sw.Stop();
                    return new AlgorithmBenchmarkEntry
                    {
                        algorithmName = algoLabel,
                        success = false,
                        computationTimeMs = sw.Elapsed.TotalMilliseconds,
                        note = "Başlangıç engel üzerinde."
                    };
                }
            }

            if (!walkableFlat[activeGoal.x * height + activeGoal.y])
            {
                if (!TryFindNearestWalkableCell(walkableFlat, width, height, activeGoal, Mathf.CeilToInt(3.0f / cellSize), out activeGoal))
                {
                    sw.Stop();
                    return new AlgorithmBenchmarkEntry
                    {
                        algorithmName = algoLabel,
                        success = false,
                        computationTimeMs = sw.Elapsed.TotalMilliseconds,
                        note = "Hedef engel üzerinde."
                    };
                }
            }

            int startIdx = activeStart.x * height + activeStart.y;
            int goalIdx = activeGoal.x * height + activeGoal.y;
            int goalX = activeGoal.x;
            int goalY = activeGoal.y;

            _openHeap.Clear();
            _visitedGen[startIdx] = gen;
            _gScore[startIdx] = 0f;
            _parentCell[startIdx] = -1;

            float startH = useHeuristic ? ComputeHeuristic(activeStart.x, activeStart.y, goalX, goalY, cellSize, connectivity) : 0f;
            HeapPush((startIdx, startH, 0f));

            int dirCount = connectivity == GridConnectivity.EightWay ? 8 : 4;
            float diagCost = cellSize * 1.4142135f;
            int expanded = 0;

            while (_openHeap.Count > 0)
            {
                if ((expanded & 1023) == 0 && token.IsCancellationRequested)
                {
                    sw.Stop();
                    return new AlgorithmBenchmarkEntry
                    {
                        algorithmName = algoLabel,
                        success = false,
                        expandedNodes = expanded,
                        computationTimeMs = sw.Elapsed.TotalMilliseconds,
                        note = "İptal edildi."
                    };
                }

                var curr = HeapPop();
                int cIdx = curr.idx;
                float currG = _gScore[cIdx];

                // Eski (daha yüksek maliyetli) yığın kaydını sezgiseli tekrar hesaplamadan atla
                if (curr.g > currG + 0.0005f)
                    continue;

                if (cIdx == goalIdx)
                {
                    sw.Stop();
                    double solveMs = sw.Elapsed.TotalMilliseconds;

                    if (buildWaypoints)
                    {
                        var raw = ReconstructPath(goalIdx, height, worldOrigin, cellSize);
                        outWaypoints = smoothPath ? SmoothGridPath(walkableFlat, width, height, worldOrigin, cellSize, raw) : raw;
                    }

                    return new AlgorithmBenchmarkEntry
                    {
                        algorithmName = algoLabel,
                        success = true,
                        pathLengthMeters = currG,
                        pathCost = currG,
                        expandedNodes = expanded,
                        computationTimeMs = solveMs,
                        note = "Geçerli yol bulundu."
                    };
                }

                expanded++;
                int cx = cIdx / height;
                int cy = cIdx - cx * height;

                for (int i = 0; i < dirCount; i++)
                {
                    int nx = cx + Dx[i];
                    int ny = cy + Dy[i];
                    if ((uint)nx >= (uint)width || (uint)ny >= (uint)height)
                        continue;

                    int nIdx = nx * height + ny;
                    if (!walkableFlat[nIdx])
                        continue;

                    if (i >= 4)
                    {
                        if (!walkableFlat[cx * height + ny] || !walkableFlat[nx * height + cy])
                            continue;
                    }

                    float tentativeG = currG + (i < 4 ? cellSize : diagCost);

                    if (_visitedGen[nIdx] != gen || tentativeG < _gScore[nIdx])
                    {
                        _visitedGen[nIdx] = gen;
                        _gScore[nIdx] = tentativeG;
                        _parentCell[nIdx] = cIdx;

                        float f = useHeuristic
                            ? tentativeG + ComputeHeuristic(nx, ny, goalX, goalY, cellSize, connectivity)
                            : tentativeG;
                        HeapPush((nIdx, f, tentativeG));
                    }
                }
            }

            sw.Stop();
            return new AlgorithmBenchmarkEntry
            {
                algorithmName = algoLabel,
                success = false,
                expandedNodes = expanded,
                computationTimeMs = sw.Elapsed.TotalMilliseconds,
                note = "Ulaşılamayan hedef (yol yok)."
            };
        }

        private static bool TryFindNearestWalkableCell(bool[] walkableFlat, int w, int h, Vector2Int center, int maxRadius, out Vector2Int found)
        {
            found = center;
            int bestDistSq = int.MaxValue;
            bool ok = false;

            for (int dx = -maxRadius; dx <= maxRadius; dx++)
            {
                int gx = center.x + dx;
                if (gx < 0 || gx >= w) continue;
                int col = gx * h;

                for (int dy = -maxRadius; dy <= maxRadius; dy++)
                {
                    int gy = center.y + dy;
                    if (gy < 0 || gy >= h) continue;
                    int dSq = dx * dx + dy * dy;
                    if (dSq >= bestDistSq || dSq > maxRadius * maxRadius) continue;

                    if (walkableFlat[col + gy])
                    {
                        bestDistSq = dSq;
                        found = new Vector2Int(gx, gy);
                        ok = true;
                    }
                }
            }
            return ok;
        }

        private static float ComputeHeuristic(int x1, int y1, int x2, int y2, float cellSize, GridConnectivity conn)
        {
            int dx = x1 >= x2 ? x1 - x2 : x2 - x1;
            int dy = y1 >= y2 ? y1 - y2 : y2 - y1;
            if (conn == GridConnectivity.FourWay)
                return (dx + dy) * cellSize;

            int minD = dx < dy ? dx : dy;
            int maxD = dx > dy ? dx : dy;
            return (maxD - minD) * cellSize + minD * (cellSize * 1.4142135f);
        }

        private List<PathWaypoint> ReconstructPath(int goalIdx, int height, Vector2 origin, float cellSize)
        {
            var list = new List<PathWaypoint>(128);
            int curr = goalIdx;
            while (curr >= 0)
            {
                int gx = curr / height;
                int gy = curr - gx * height;
                list.Add(new PathWaypoint
                {
                    position = new Vector3(origin.x + (gx + 0.5f) * cellSize, 0.15f, origin.y + (gy + 0.5f) * cellSize),
                    isReverse = false
                });
                curr = _parentCell[curr];
            }
            list.Reverse();
            return list;
        }

        private static List<PathWaypoint> SmoothGridPath(
            bool[] walkableFlat, int width, int height, Vector2 origin, float cellSize, List<PathWaypoint> raw)
        {
            if (raw == null || raw.Count <= 2) return raw;

            var pulled = new List<PathWaypoint>(64) { raw[0] };
            int anchor = 0;

            while (anchor < raw.Count - 1)
            {
                int next = anchor + 1;
                Vector3 aPos = raw[anchor].position;

                for (int probe = Mathf.Min(raw.Count - 1, anchor + 80); probe > anchor + 1; probe--)
                {
                    if (HasLineOfSight(walkableFlat, width, height, origin, cellSize, aPos, raw[probe].position))
                    {
                        next = probe;
                        break;
                    }
                }

                Vector3 bPos = raw[next].position;
                float dist = Vector3.Distance(aPos, bPos);
                int sub = Mathf.Max(1, Mathf.CeilToInt(dist / 3.5f));
                for (int s = 1; s <= sub; s++)
                {
                    pulled.Add(new PathWaypoint
                    {
                        position = Vector3.Lerp(aPos, bPos, (float)s / sub),
                        isReverse = false
                    });
                }

                anchor = next;
            }

            for (int i = 1; i < pulled.Count - 1; i++)
            {
                Vector2 p0 = new Vector2(pulled[i - 1].position.x, pulled[i - 1].position.z);
                Vector2 p1 = new Vector2(pulled[i].position.x, pulled[i].position.z);
                Vector2 p2 = new Vector2(pulled[i + 1].position.x, pulled[i + 1].position.z);
                Vector2 d1 = p1 - p0;
                Vector2 d2 = p2 - p1;
                if (d1.sqrMagnitude > 0.001f && d2.sqrMagnitude > 0.001f)
                {
                    PathWaypoint wp = pulled[i];
                    wp.curvatureDeg = Vector2.Angle(d1.normalized, d2.normalized);
                    pulled[i] = wp;
                }
            }

            return pulled;
        }

        private static bool HasLineOfSight(bool[] walkableFlat, int w, int h, Vector2 origin, float cellSize, Vector3 a, Vector3 b)
        {
            float dist = Vector2.Distance(new Vector2(a.x, a.z), new Vector2(b.x, b.z));
            int steps = Mathf.Max(2, Mathf.CeilToInt(dist / (cellSize * 0.6f)));
            for (int i = 1; i < steps; i++)
            {
                float t = (float)i / steps;
                float wx = Mathf.Lerp(a.x, b.x, t);
                float wz = Mathf.Lerp(a.z, b.z, t);
                int gx = Mathf.FloorToInt((wx - origin.x) / cellSize);
                int gy = Mathf.FloorToInt((wz - origin.y) / cellSize);
                if (gx < 0 || gx >= w || gy < 0 || gy >= h || !walkableFlat[gx * h + gy])
                    return false;
            }
            return true;
        }

        private void HeapPush((int idx, float f, float g) item)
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

        private (int idx, float f, float g) HeapPop()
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
    }
}

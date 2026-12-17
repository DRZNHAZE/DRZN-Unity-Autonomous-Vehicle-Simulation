using UnityEngine;

namespace DRZN
{
    [DefaultExecutionOrder(-200)]
    public class GridMapBuilder : MonoBehaviour
    {
        [Header("Harita Sınırları ve Çözünürlük")]
        public Vector2 worldOrigin = new Vector2(-137.5f, -112.5f);
        public Vector2 gridSize = new Vector2(275f, 225f);
        public float cellSize = 0.5f;

        [Header("Araç ve Güvenlik Payı")]
        public float vehicleHalfWidth = 1.0f;
        public float planningWallMargin = 0.25f;
        public LayerMask staticObstacleMask;

        [Header("Dikey Tarama Aralığı (Kaldırım / Bordür Dahil)")]
        public float groundElevation = 0f;
        public float minObstacleHeight = 0.03f;
        public float maxObstacleHeight = 2.40f;

        [Header("Gizmos Görselleştirme")]
        public bool drawGizmos = true;
        public bool drawWalkableCells = false;
        public bool drawLaneField = false;

        [Header("Şerit Alanı ve Trafik Kuralları")]
        public float laneCellSize = 1f;
        public float laneMinRoadWidth = 6f;
        public float intersectionSpanThreshold = 13f;
        public float offroadSpanThreshold = 22f;
        public float deadEndZoneLength = 16f;
        public bool rightHandTraffic = true;

        public int Width { get; private set; }
        public int Height { get; private set; }
        public byte[] CellStates { get; private set; }
        public bool[] WalkableFlat { get; private set; }
        public float[] ObstacleDistMeters { get; private set; }

        public int LaneWidth { get; private set; }
        public int LaneHeight { get; private set; }
        public byte[] LaneTypes { get; private set; }
        public float[] LaneHeadingRad { get; private set; }
        public float[] LaneAxisRad { get; private set; }
        public float[] LaneCenterError { get; private set; }

        // Holonomik sezgisel (2D wavefront) için hızlandırılmış kaba ızgara
        public int CoarseStride { get; private set; }
        public int CoarseWidth { get; private set; }
        public int CoarseHeight { get; private set; }
        public float CoarseCellSize { get; private set; }
        public bool[] CoarseWalkable { get; private set; }

        private float[] _edtColSq;
        private int[] _edtV;
        private float[] _edtZ;
        private float[] _edtF;

        private void Awake()
        {
            BuildGrid();
        }

        [ContextMenu("Izgarayı Yeniden Oluştur")]
        public void BuildGrid()
        {
            cellSize = Mathf.Max(0.1f, cellSize);
            Width = Mathf.Max(1, Mathf.CeilToInt(gridSize.x / cellSize));
            Height = Mathf.Max(1, Mathf.CeilToInt(gridSize.y / cellSize));

            int totalCells = Width * Height;
            if (CellStates == null || CellStates.Length != totalCells)
            {
                CellStates = new byte[totalCells];
                WalkableFlat = new bool[totalCells];
                ObstacleDistMeters = new float[totalCells];
                _edtColSq = new float[totalCells];
            }

            float scanSpan = Mathf.Max(0.1f, maxObstacleHeight - minObstacleHeight);
            float boxCenterY = groundElevation + minObstacleHeight + scanSpan * 0.5f;
            Vector3 halfExtents = new Vector3(cellSize * 0.48f, scanSpan * 0.5f, cellSize * 0.48f);
            float rayStartY = groundElevation + maxObstacleHeight;

            for (int gx = 0; gx < Width; gx++)
            {
                int col = gx * Height;
                float wx = worldOrigin.x + (gx + 0.5f) * cellSize;

                for (int gy = 0; gy < Height; gy++)
                {
                    float wz = worldOrigin.y + (gy + 0.5f) * cellSize;

                    bool hitBox = Physics.CheckBox(
                        new Vector3(wx, boxCenterY, wz),
                        halfExtents,
                        Quaternion.identity,
                        staticObstacleMask,
                        QueryTriggerInteraction.Ignore);

                    bool hitSurface = !hitBox && Physics.Raycast(
                        new Vector3(wx, rayStartY, wz),
                        Vector3.down,
                        scanSpan,
                        staticObstacleMask,
                        QueryTriggerInteraction.Ignore);

                    CellStates[col + gy] = (hitBox || hitSurface) ? (byte)1 : (byte)0;
                }
            }

            RebuildDistanceFieldAndInflation();
        }

        public void ApplyVisionRawMask(byte[] visionRawCells, int w, int h)
        {
            if (visionRawCells == null || w != Width || h != Height) return;
            for (int i = 0; i < CellStates.Length; i++)
                CellStates[i] = visionRawCells[i] == 1 ? (byte)1 : (byte)0;

            RebuildDistanceFieldAndInflation();
        }

        /// <summary>
        /// O(N) ayrılabilir 2B Öklid Mesafe Dönüşümü (Felzenszwalb-Huttenlocher EDT) ile
        /// hem güvenlik şişirmesini (inflation) hem de sürekli engel mesafe alanını hesaplar.
        /// </summary>
        private void RebuildDistanceFieldAndInflation()
        {
            int w = Width;
            int h = Height;
            int totalCells = w * h;

            if (_edtColSq == null || _edtColSq.Length != totalCells)
                _edtColSq = new float[totalCells];
            if (ObstacleDistMeters == null || ObstacleDistMeters.Length != totalCells)
                ObstacleDistMeters = new float[totalCells];
            if (_edtV == null || _edtV.Length < w)
            {
                _edtV = new int[w];
                _edtZ = new float[w + 1];
                _edtF = new float[w];
            }

            const float infSq = 1e12f;
            bool hasAnyObstacle = false;

            // 1. Geçiş: Sütunlar boyunca 1B karesel mesafe
            for (int gx = 0; gx < w; gx++)
            {
                int col = gx * h;
                int dist = w + h + 1024;
                for (int gy = 0; gy < h; gy++)
                {
                    if (CellStates[col + gy] == 1)
                    {
                        dist = 0;
                        hasAnyObstacle = true;
                    }
                    else
                    {
                        dist++;
                    }
                    _edtColSq[col + gy] = dist > w + h ? infSq : (float)(dist * dist);
                }

                dist = w + h + 1024;
                for (int gy = h - 1; gy >= 0; gy--)
                {
                    if (CellStates[col + gy] == 1)
                        dist = 0;
                    else
                        dist++;

                    if (dist <= w + h)
                    {
                        float dSq = (float)(dist * dist);
                        if (dSq < _edtColSq[col + gy])
                            _edtColSq[col + gy] = dSq;
                    }
                }
            }

            float totalMargin = vehicleHalfWidth + planningWallMargin;
            int inflateRadius = Mathf.Max(1, Mathf.CeilToInt(totalMargin / cellSize));
            float inflateRadiusSq = inflateRadius * inflateRadius + 0.0001f;

            if (!hasAnyObstacle)
            {
                for (int i = 0; i < totalCells; i++)
                {
                    CellStates[i] = 0;
                    WalkableFlat[i] = true;
                    ObstacleDistMeters[i] = 999f;
                }
                BuildCoarseGrid();
                BuildLaneField();
                return;
            }

            // 2. Geçiş: Satırlar boyunca parabol alt zarfı (lower envelope)
            for (int gy = 0; gy < h; gy++)
            {
                for (int gx = 0; gx < w; gx++)
                    _edtF[gx] = _edtColSq[gx * h + gy];

                int k = 0;
                _edtV[0] = 0;
                _edtZ[0] = float.NegativeInfinity;
                _edtZ[1] = float.PositiveInfinity;

                for (int q = 1; q < w; q++)
                {
                    float fq = _edtF[q] + q * q;
                    int vk = _edtV[k];
                    float s = (fq - (_edtF[vk] + vk * vk)) / (2f * (q - vk));

                    while (k > 0 && s <= _edtZ[k])
                    {
                        k--;
                        vk = _edtV[k];
                        s = (fq - (_edtF[vk] + vk * vk)) / (2f * (q - vk));
                    }

                    k++;
                    _edtV[k] = q;
                    _edtZ[k] = s;
                    _edtZ[k + 1] = float.PositiveInfinity;
                }

                k = 0;
                for (int gx = 0; gx < w; gx++)
                {
                    while (_edtZ[k + 1] < gx)
                        k++;

                    int dx = gx - _edtV[k];
                    float minDistSq = dx * dx + _edtF[_edtV[k]];
                    int idx = gx * h + gy;

                    if (minDistSq <= 0.0001f)
                    {
                        CellStates[idx] = 1;
                        WalkableFlat[idx] = false;
                        ObstacleDistMeters[idx] = 0f;
                    }
                    else if (minDistSq <= inflateRadiusSq)
                    {
                        CellStates[idx] = 2;
                        WalkableFlat[idx] = false;
                        ObstacleDistMeters[idx] = Mathf.Sqrt(minDistSq) * cellSize;
                    }
                    else
                    {
                        CellStates[idx] = 0;
                        WalkableFlat[idx] = true;
                        ObstacleDistMeters[idx] = Mathf.Sqrt(minDistSq) * cellSize;
                    }
                }
            }

            BuildCoarseGrid();
            BuildLaneField();
        }

        private void BuildCoarseGrid()
        {
            CoarseStride = cellSize <= 0.35f ? 2 : 1;
            CoarseCellSize = cellSize * CoarseStride;
            CoarseWidth = Mathf.Max(1, (Width + CoarseStride - 1) / CoarseStride);
            CoarseHeight = Mathf.Max(1, (Height + CoarseStride - 1) / CoarseStride);

            int coarseTotal = CoarseWidth * CoarseHeight;
            if (CoarseWalkable == null || CoarseWalkable.Length != coarseTotal)
                CoarseWalkable = new bool[coarseTotal];

            if (CoarseStride == 1)
            {
                System.Array.Copy(WalkableFlat, CoarseWalkable, coarseTotal);
                return;
            }

            for (int cx = 0; cx < CoarseWidth; cx++)
            {
                int fineStartX = cx * CoarseStride;
                int fineEndX = Mathf.Min(Width, fineStartX + CoarseStride);
                int cCol = cx * CoarseHeight;

                for (int cy = 0; cy < CoarseHeight; cy++)
                {
                    int fineStartY = cy * CoarseStride;
                    int fineEndY = Mathf.Min(Height, fineStartY + CoarseStride);
                    bool anyWalkable = false;

                    for (int fx = fineStartX; fx < fineEndX && !anyWalkable; fx++)
                    {
                        int fCol = fx * Height;
                        for (int fy = fineStartY; fy < fineEndY; fy++)
                        {
                            if (WalkableFlat[fCol + fy])
                            {
                                anyWalkable = true;
                                break;
                            }
                        }
                    }

                    CoarseWalkable[cCol + cy] = anyWalkable;
                }
            }
        }

        private void BuildLaneField()
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();

            float lCell = Mathf.Max(0.5f, laneCellSize);
            LaneWidth = Mathf.Max(1, Mathf.CeilToInt(gridSize.x / lCell));
            LaneHeight = Mathf.Max(1, Mathf.CeilToInt(gridSize.y / lCell));
            int totalLaneCells = LaneWidth * LaneHeight;

            if (LaneTypes == null || LaneTypes.Length != totalLaneCells)
            {
                LaneTypes = new byte[totalLaneCells];
                LaneHeadingRad = new float[totalLaneCells];
                LaneAxisRad = new float[totalLaneCells];
                LaneCenterError = new float[totalLaneCells];
            }

            float[] dirCos = new float[16];
            float[] dirSin = new float[16];
            for (int k = 0; k < 16; k++)
            {
                float ang = k * Mathf.PI / 16f;
                dirCos[k] = Mathf.Cos(ang);
                dirSin[k] = Mathf.Sin(ang);
            }

            float obsThreshold = cellSize * 0.75f;
            float maxX = worldOrigin.x + Width * cellSize;
            float maxZ = worldOrigin.y + Height * cellSize;
            float offroadMinClearance = offroadSpanThreshold * 0.5f;

            // Geçiş 1: Hücre sınıflandırma ve şerit yönü hesaplama
            for (int lx = 0; lx < LaneWidth; lx++)
            {
                int lCol = lx * LaneHeight;
                float wx = worldOrigin.x + (lx + 0.5f) * lCell;

                for (int lz = 0; lz < LaneHeight; lz++)
                {
                    int idx = lCol + lz;
                    float wz = worldOrigin.y + (lz + 0.5f) * lCell;

                    if (wx < worldOrigin.x || wx >= maxX || wz < worldOrigin.y || wz >= maxZ)
                    {
                        LaneTypes[idx] = (byte)LaneCellType.Blocked;
                        LaneHeadingRad[idx] = float.NaN;
                        LaneAxisRad[idx] = float.NaN;
                        LaneCenterError[idx] = 0f;
                        continue;
                    }

                    float centerDist = SampleObstacleDistanceUnchecked(wx, wz);
                    if (centerDist <= obsThreshold)
                    {
                        LaneTypes[idx] = (byte)LaneCellType.Blocked;
                        LaneHeadingRad[idx] = float.NaN;
                        LaneAxisRad[idx] = float.NaN;
                        LaneCenterError[idx] = 0f;
                        continue;
                    }

                    // En yakın engele mesafe >= offroadSpanThreshold/2 ise tüm yönlerde açıklık >= offroadSpanThreshold olur
                    if (centerDist >= offroadMinClearance)
                    {
                        LaneTypes[idx] = (byte)LaneCellType.Offroad;
                        LaneHeadingRad[idx] = float.NaN;
                        LaneAxisRad[idx] = float.NaN;
                        LaneCenterError[idx] = 0f;
                        continue;
                    }

                    float bestSpan = float.PositiveInfinity;
                    int bestK = 0;
                    float bestDPos = 0f;
                    float bestDNeg = 0f;

                    for (int k = 0; k < 16; k++)
                    {
                        float dx = dirCos[k];
                        float dz = dirSin[k];
                        float dPos = MarchObstacleDistance(wx, wz, dx, dz, 30f, obsThreshold);
                        float dNeg = MarchObstacleDistance(wx, wz, -dx, -dz, 30f, obsThreshold);
                        float span = dPos + dNeg;
                        if (span < bestSpan)
                        {
                            bestSpan = span;
                            bestK = k;
                            bestDPos = dPos;
                            bestDNeg = dNeg;
                        }
                    }

                    if (bestSpan >= offroadSpanThreshold)
                    {
                        LaneTypes[idx] = (byte)LaneCellType.Offroad;
                        LaneHeadingRad[idx] = float.NaN;
                        LaneAxisRad[idx] = float.NaN;
                        LaneCenterError[idx] = 0f;
                    }
                    else if (bestSpan >= intersectionSpanThreshold)
                    {
                        LaneTypes[idx] = (byte)LaneCellType.Intersection;
                        LaneHeadingRad[idx] = float.NaN;
                        LaneAxisRad[idx] = float.NaN;
                        LaneCenterError[idx] = 0f;
                    }
                    else if (bestSpan < laneMinRoadWidth)
                    {
                        LaneTypes[idx] = (byte)LaneCellType.Free;
                        LaneHeadingRad[idx] = float.NaN;
                        LaneAxisRad[idx] = float.NaN;
                        LaneCenterError[idx] = 0f;
                    }
                    else
                    {
                        LaneTypes[idx] = (byte)LaneCellType.Lane;
                        float perpX = dirCos[bestK];
                        float perpZ = dirSin[bestK];
                        float axisX = -perpZ;
                        float axisZ = perpX;
                        LaneAxisRad[idx] = Mathf.Atan2(axisZ, axisX);

                        float s = (bestDNeg - bestDPos) * 0.5f;
                        float sign = s >= 0f ? 1f : -1f;
                        if (!rightHandTraffic) sign = -sign;
                        LaneHeadingRad[idx] = Mathf.Atan2(axisZ * sign, axisX * sign);

                        LaneCenterError[idx] = Mathf.Abs(Mathf.Abs(s) - bestSpan * 0.25f);
                    }
                }
            }

            // Geçiş 2: Çıkmaz sokak (DeadEnd) bölgelerini işaretle
            for (int lx = 0; lx < LaneWidth; lx++)
            {
                int lCol = lx * LaneHeight;
                float wx = worldOrigin.x + (lx + 0.5f) * lCell;

                for (int lz = 0; lz < LaneHeight; lz++)
                {
                    int idx = lCol + lz;
                    if (LaneTypes[idx] != (byte)LaneCellType.Lane)
                        continue;

                    float wz = worldOrigin.y + (lz + 0.5f) * lCell;
                    float axisRad = LaneAxisRad[idx];
                    float ax = Mathf.Cos(axisRad);
                    float az = Mathf.Sin(axisRad);

                    if (CheckDeadEndAlongAxis(wx, wz, ax, az, lCell) ||
                        CheckDeadEndAlongAxis(wx, wz, -ax, -az, lCell))
                    {
                        LaneTypes[idx] = (byte)LaneCellType.DeadEnd;
                    }
                }
            }

            sw.Stop();
            Debug.Log($"[GridMapBuilder] Şerit alanı oluşturuldu ({LaneWidth}x{LaneHeight}, {sw.Elapsed.TotalMilliseconds:F1} ms)");
        }

        private bool CheckDeadEndAlongAxis(float startX, float startZ, float dirX, float dirZ, float lCell)
        {
            for (float d = 1f; d <= deadEndZoneLength; d += 1f)
            {
                float px = startX + dirX * d;
                float pz = startZ + dirZ * d;
                int lx = Mathf.FloorToInt((px - worldOrigin.x) / lCell);
                int lz = Mathf.FloorToInt((pz - worldOrigin.y) / lCell);

                if ((uint)lx >= (uint)LaneWidth || (uint)lz >= (uint)LaneHeight)
                    return true;

                LaneCellType t = (LaneCellType)LaneTypes[lx * LaneHeight + lz];
                if (t == LaneCellType.Blocked)
                    return true;
                if (t == LaneCellType.Intersection || t == LaneCellType.Offroad)
                    return false;
            }
            return false;
        }

        private float SampleObstacleDistanceUnchecked(float wx, float wz)
        {
            int gx = Mathf.FloorToInt((wx - worldOrigin.x) / cellSize);
            int gy = Mathf.FloorToInt((wz - worldOrigin.y) / cellSize);
            if ((uint)gx >= (uint)Width || (uint)gy >= (uint)Height) return 0f;
            return ObstacleDistMeters[gx * Height + gy];
        }

        private float MarchObstacleDistance(float startX, float startZ, float dirX, float dirZ, float maxDist, float obsThreshold)
        {
            float d = 0f;
            float minStep = cellSize * 0.5f;
            while (d < maxDist)
            {
                float px = startX + dirX * d;
                float pz = startZ + dirZ * d;
                int gx = Mathf.FloorToInt((px - worldOrigin.x) / cellSize);
                int gy = Mathf.FloorToInt((pz - worldOrigin.y) / cellSize);
                if ((uint)gx >= (uint)Width || (uint)gy >= (uint)Height)
                    return d;

                float sample = ObstacleDistMeters[gx * Height + gy];
                if (sample <= obsThreshold)
                    return d;

                float step = (sample - obsThreshold) * 0.9f;
                if (step < minStep) step = minStep;
                d += step;
            }
            return maxDist;
        }

        public bool TryGetLaneInfo(float wx, float wz, out LaneCellType type, out float headingRad, out float centerErr)
        {
            if (LaneTypes == null || LaneWidth <= 0 || LaneHeight <= 0)
            {
                type = LaneCellType.Free;
                headingRad = float.NaN;
                centerErr = 0f;
                return false;
            }

            float lCell = Mathf.Max(0.5f, laneCellSize);
            int lx = Mathf.FloorToInt((wx - worldOrigin.x) / lCell);
            int lz = Mathf.FloorToInt((wz - worldOrigin.y) / lCell);
            if ((uint)lx >= (uint)LaneWidth || (uint)lz >= (uint)LaneHeight)
            {
                type = LaneCellType.Blocked;
                headingRad = float.NaN;
                centerErr = 0f;
                return false;
            }

            int idx = lx * LaneHeight + lz;
            type = (LaneCellType)LaneTypes[idx];
            headingRad = LaneHeadingRad[idx];
            centerErr = LaneCenterError[idx];
            return true;
        }

        /// <summary>
        /// Verilen dünya hedef noktasını en yakın yola çeker ve iki şeritli yolda
        /// şerit orta çizgisinde/kaldırım kenarında kalmayacak şekilde bulunduğu şeridi ortalar.
        /// </summary>
        public bool TrySnapToLaneCenter(Vector3 worldPos, float maxSearchRadius, out Vector3 snappedWorld)
        {
            snappedWorld = worldPos;
            if (WalkableFlat == null || !IsInBounds(worldPos))
                return false;

            if (LaneTypes == null || ObstacleDistMeters == null || LaneWidth <= 0 || LaneHeight <= 0)
                return TrySnapToNearestWalkable(worldPos, maxSearchRadius, out _, out snappedWorld);

            float lCell = Mathf.Max(0.5f, laneCellSize);
            float obsThreshold = cellSize * 0.75f;
            float minSafeDist = Mathf.Max(0.8f, vehicleHalfWidth + 0.25f);

            Vector2 base2D = new Vector2(worldPos.x, worldPos.z);
            TryGetLaneInfo(base2D.x, base2D.y, out LaneCellType currType, out _, out _);
            float currObsDist = SampleObstacleDistanceUnchecked(base2D.x, base2D.y);

            bool needSnapToRoad = currObsDist < minSafeDist ||
                                  (currType != LaneCellType.Lane && currType != LaneCellType.Intersection && currType != LaneCellType.DeadEnd);

            if (needSnapToRoad)
            {
                int cLx = Mathf.FloorToInt((base2D.x - worldOrigin.x) / lCell);
                int cLz = Mathf.FloorToInt((base2D.y - worldOrigin.y) / lCell);
                int rCells = Mathf.CeilToInt(maxSearchRadius / lCell);
                float maxDistSq = maxSearchRadius * maxSearchRadius;

                float bestLaneDistSq = float.PositiveInfinity;
                Vector2 bestLanePt = base2D;
                bool foundLane = false;

                float bestOtherDistSq = float.PositiveInfinity;
                Vector2 bestOtherPt = base2D;
                bool foundOther = false;

                for (int dx = -rCells; dx <= rCells; dx++)
                {
                    int lx = cLx + dx;
                    if ((uint)lx >= (uint)LaneWidth) continue;
                    float wx = worldOrigin.x + (lx + 0.5f) * lCell;
                    float ddx = wx - base2D.x;

                    for (int dz = -rCells; dz <= rCells; dz++)
                    {
                        int lz = cLz + dz;
                        if ((uint)lz >= (uint)LaneHeight) continue;
                        float wz = worldOrigin.y + (lz + 0.5f) * lCell;
                        float ddz = wz - base2D.y;
                        float dSq = ddx * ddx + ddz * ddz;
                        if (dSq > maxDistSq) continue;

                        if (SampleObstacleDistanceUnchecked(wx, wz) < minSafeDist)
                            continue;

                        LaneCellType lt = (LaneCellType)LaneTypes[lx * LaneHeight + lz];
                        if (lt == LaneCellType.Lane)
                        {
                            if (dSq < bestLaneDistSq)
                            {
                                bestLaneDistSq = dSq;
                                bestLanePt = new Vector2(wx, wz);
                                foundLane = true;
                            }
                        }
                        else if (lt == LaneCellType.Intersection || lt == LaneCellType.DeadEnd)
                        {
                            if (dSq < bestOtherDistSq)
                            {
                                bestOtherDistSq = dSq;
                                bestOtherPt = new Vector2(wx, wz);
                                foundOther = true;
                            }
                        }
                    }
                }

                if (foundLane)
                    base2D = bestLanePt;
                else if (foundOther)
                    base2D = bestOtherPt;
                else
                    return TrySnapToNearestWalkable(worldPos, maxSearchRadius, out _, out snappedWorld);
            }

            int bLx = Mathf.Clamp(Mathf.FloorToInt((base2D.x - worldOrigin.x) / lCell), 0, LaneWidth - 1);
            int bLz = Mathf.Clamp(Mathf.FloorToInt((base2D.y - worldOrigin.y) / lCell), 0, LaneHeight - 1);
            int bIdx = bLx * LaneHeight + bLz;

            if ((LaneCellType)LaneTypes[bIdx] == LaneCellType.Lane && !float.IsNaN(LaneAxisRad[bIdx]))
            {
                float axisRad = LaneAxisRad[bIdx];
                float perpX = Mathf.Sin(axisRad);
                float perpZ = -Mathf.Cos(axisRad);

                float dPos = MarchObstacleDistance(base2D.x, base2D.y, perpX, perpZ, 24f, obsThreshold);
                float dNeg = MarchObstacleDistance(base2D.x, base2D.y, -perpX, -perpZ, 24f, obsThreshold);
                float span = dPos + dNeg;

                if (span >= laneMinRoadWidth && span < intersectionSpanThreshold)
                {
                    float s = (dNeg - dPos) * 0.5f;
                    float targetOffset = (s >= 0f ? 1f : -1f) * (span * 0.25f);
                    Vector2 centered = base2D + new Vector2(perpX, perpZ) * (targetOffset - s);

                    Vector2Int gCell = WorldToGrid(new Vector3(centered.x, worldPos.y, centered.y));
                    if (WalkableFlat[gCell.x * Height + gCell.y] && SampleObstacleDistance(centered.x, centered.y) >= minSafeDist)
                        base2D = centered;
                }
            }

            snappedWorld = new Vector3(base2D.x, worldPos.y, base2D.y);
            return true;
        }

        public bool IsInBounds(Vector3 worldPos)
        {
            float rx = worldPos.x - worldOrigin.x;
            float rz = worldPos.z - worldOrigin.y;
            return rx >= 0f && rz >= 0f && rx < Width * cellSize && rz < Height * cellSize;
        }

        public bool TryWorldToGrid(Vector3 worldPos, out Vector2Int gridPos)
        {
            int gx = Mathf.FloorToInt((worldPos.x - worldOrigin.x) / cellSize);
            int gy = Mathf.FloorToInt((worldPos.z - worldOrigin.y) / cellSize);
            if (gx < 0 || gx >= Width || gy < 0 || gy >= Height)
            {
                gridPos = new Vector2Int(Mathf.Clamp(gx, 0, Width - 1), Mathf.Clamp(gy, 0, Height - 1));
                return false;
            }
            gridPos = new Vector2Int(gx, gy);
            return true;
        }

        public Vector2Int WorldToGrid(Vector3 worldPos)
        {
            int gx = Mathf.Clamp(Mathf.FloorToInt((worldPos.x - worldOrigin.x) / cellSize), 0, Width - 1);
            int gy = Mathf.Clamp(Mathf.FloorToInt((worldPos.z - worldOrigin.y) / cellSize), 0, Height - 1);
            return new Vector2Int(gx, gy);
        }

        public Vector3 GridToWorld(int gx, int gy)
        {
            return new Vector3(
                worldOrigin.x + (gx + 0.5f) * cellSize,
                groundElevation,
                worldOrigin.y + (gy + 0.5f) * cellSize);
        }

        public float SampleObstacleDistance(float wx, float wz)
        {
            if (ObstacleDistMeters == null) return 0f;
            int gx = Mathf.FloorToInt((wx - worldOrigin.x) / cellSize);
            int gy = Mathf.FloorToInt((wz - worldOrigin.y) / cellSize);
            if (gx < 0 || gx >= Width || gy < 0 || gy >= Height) return 0f;
            return ObstacleDistMeters[gx * Height + gy];
        }

        public bool TrySnapToNearestWalkable(Vector3 worldPos, float maxRadiusMeters, out Vector2Int snappedCell, out Vector3 snappedWorld)
        {
            snappedCell = WorldToGrid(worldPos);
            snappedWorld = worldPos;
            if (WalkableFlat == null || !IsInBounds(worldPos))
                return false;

            int cGx = snappedCell.x;
            int cGy = snappedCell.y;
            if (WalkableFlat[cGx * Height + cGy])
            {
                snappedWorld = GridToWorld(cGx, cGy);
                snappedWorld.y = worldPos.y;
                return true;
            }

            int rCells = Mathf.CeilToInt(maxRadiusMeters / cellSize);
            float maxDistSq = maxRadiusMeters * maxRadiusMeters;
            float bestScore = float.PositiveInfinity;
            bool found = false;

            for (int dx = -rCells; dx <= rCells; dx++)
            {
                int gx = cGx + dx;
                if (gx < 0 || gx >= Width) continue;
                int col = gx * Height;
                float wx = worldOrigin.x + (gx + 0.5f) * cellSize;

                for (int dy = -rCells; dy <= rCells; dy++)
                {
                    int gy = cGy + dy;
                    if (gy < 0 || gy >= Height) continue;
                    if (!WalkableFlat[col + gy]) continue;

                    float wz = worldOrigin.y + (gy + 0.5f) * cellSize;
                    float dSq = (wx - worldPos.x) * (wx - worldPos.x) + (wz - worldPos.z) * (wz - worldPos.z);
                    if (dSq > maxDistSq) continue;

                    // Yakın ama aynı zamanda kaldırımdan biraz daha güvenli hücreyi tercih et
                    float obsBonus = ObstacleDistMeters != null ? Mathf.Min(0.6f, ObstacleDistMeters[col + gy] * 0.1f) : 0f;
                    float score = Mathf.Sqrt(dSq) - obsBonus;
                    if (score < bestScore)
                    {
                        bestScore = score;
                        snappedCell = new Vector2Int(gx, gy);
                        snappedWorld = new Vector3(wx, worldPos.y, wz);
                        found = true;
                    }
                }
            }

            return found;
        }

        private void OnDrawGizmosSelected()
        {
            if (!drawGizmos) return;

            Vector3 mapCenter = new Vector3(
                worldOrigin.x + gridSize.x * 0.5f,
                groundElevation + 0.05f,
                worldOrigin.y + gridSize.y * 0.5f);
            Gizmos.color = new Color(0.2f, 0.8f, 1.0f, 0.6f);
            Gizmos.DrawWireCube(mapCenter, new Vector3(gridSize.x, 0.2f, gridSize.y));

            if (CellStates == null) return;

            int total = Width * Height;
            int stride = Mathf.Max(1, Mathf.CeilToInt(Mathf.Sqrt(total / 16000f)));
            Vector3 cubeSize = new Vector3(cellSize * stride * 0.90f, 0.05f, cellSize * stride * 0.90f);

            for (int gx = 0; gx < Width; gx += stride)
            {
                int col = gx * Height;
                for (int gy = 0; gy < Height; gy += stride)
                {
                    byte state = CellStates[col + gy];
                    if (state == 0 && !drawWalkableCells)
                        continue;

                    if (state == 0)
                        Gizmos.color = new Color(0.15f, 0.85f, 0.25f, 0.22f);
                    else if (state == 1)
                        Gizmos.color = new Color(0.95f, 0.20f, 0.20f, 0.55f);
                    else
                        Gizmos.color = new Color(0.95f, 0.80f, 0.15f, 0.35f);

                    Vector3 pos = GridToWorld(gx, gy) + Vector3.up * 0.08f;
                    Gizmos.DrawCube(pos, cubeSize);
                }
            }

            if (drawLaneField && LaneTypes != null)
            {
                float lCell = Mathf.Max(0.5f, laneCellSize);
                for (int lx = 0; lx < LaneWidth; lx += 3)
                {
                    int lCol = lx * LaneHeight;
                    float wx = worldOrigin.x + (lx + 0.5f) * lCell;
                    for (int lz = 0; lz < LaneHeight; lz += 3)
                    {
                        int idx = lCol + lz;
                        LaneCellType lt = (LaneCellType)LaneTypes[idx];
                        if (lt == LaneCellType.Offroad || lt == LaneCellType.Blocked) continue;

                        float wz = worldOrigin.y + (lz + 0.5f) * lCell;
                        Vector3 p = new Vector3(wx, groundElevation + 0.2f, wz);

                        if (lt == LaneCellType.Lane)
                            Gizmos.color = new Color(0.2f, 0.95f, 0.35f, 0.85f);
                        else if (lt == LaneCellType.Intersection)
                            Gizmos.color = new Color(0.25f, 0.65f, 1.0f, 0.85f);
                        else if (lt == LaneCellType.DeadEnd)
                            Gizmos.color = new Color(1.0f, 0.55f, 0.1f, 0.85f);
                        else
                            Gizmos.color = new Color(0.75f, 0.75f, 0.75f, 0.7f);

                        float h = LaneHeadingRad[idx];
                        if (!float.IsNaN(h))
                        {
                            Vector3 dir = new Vector3(Mathf.Cos(h), 0f, Mathf.Sin(h));
                            Gizmos.DrawLine(p - dir * 0.45f, p + dir * 0.65f);
                        }
                        else
                        {
                            Gizmos.DrawSphere(p, 0.22f);
                        }
                    }
                }
            }
        }
    }
}

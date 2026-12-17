using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;

namespace DRZN
{
    [DefaultExecutionOrder(100)]
    [RequireComponent(typeof(RectTransform))]
    public class MinimapClickNavigator : MonoBehaviour,
        IPointerClickHandler, IScrollHandler,
        IPointerDownHandler, IBeginDragHandler, IDragHandler, IEndDragHandler
    {
        [Header("Sistem Referansları")]
        public AutonomousDriver driver;
        public GridMapBuilder gridBuilder;
        public Camera minimapCamera;
        public RectTransform minimapRect;

        [Header("Hedef İşaretçi (Havuz / Bekleme Noktası)")]
        public Transform targetMarker;
        public Transform markerRestTransform;
        public LayerMask groundMask;

        [Header("Şerit & Kaldırım Normalizasyon Ayarları")]
        public bool enableLaneNormalization = true;
        [Tooltip("Kaldırım/engel üzerinde tıklanırsa en yakın yola çekme yarıçapı (m)")]
        public float maxSnapSearchRadius = 8.5f;
        [Tooltip("Hedef noktanın kaldırım kenarından minimum uzaklığı (m)")]
        public float minCurbClearance = 0.95f;
        [Tooltip("Bu genişliğin altındaki yollar tek şerit kabul edilip tam ortaya hizalanır (m)")]
        public float singleLaneMaxWidth = 5.8f;
        [Tooltip("Bu genişliğin üstündeki açık alanlar (kavşak meydanı) şeride kaydırılmaz (m)")]
        public float intersectionMaxWidth = 13.5f;

        [Header("Minimap Yakınlaştırma ve Gezinme (QoL)")]
        public bool enableScrollZoom = true;
        public float minOrthoSize = 35f;
        public float maxOrthoSize = 130f;
        public float zoomStep = 8f;

        public bool IsFollowingEgo => _followEgo;

        private Vector3 _initialCamPos;
        private float _initialOrthoSize = 90f;
        private bool _hasInitialCamPose;
        private bool _dragged;
        private bool _followEgo;

        private static readonly Vector2[] ScanDirs = BuildScanDirections();

        private static Vector2[] BuildScanDirections()
        {
            var dirs = new Vector2[18];
            for (int i = 0; i < 18; i++)
            {
                float rad = (i * 10f) * Mathf.Deg2Rad;
                dirs[i] = new Vector2(Mathf.Cos(rad), Mathf.Sin(rad));
            }
            return dirs;
        }

        private void Awake()
        {
            if (minimapRect == null)
                minimapRect = GetComponent<RectTransform>();

            if (TryGetComponent(out Graphic uiGraphic))
                uiGraphic.raycastTarget = true;

            if (gridBuilder == null && driver != null)
                gridBuilder = driver.gridBuilder;

            if (groundMask.value == 0)
                groundMask = LayerMask.GetMask("Ground", "Default");

            if (minimapCamera != null)
            {
                _initialCamPos = minimapCamera.transform.position;
                _initialOrthoSize = minimapCamera.orthographicSize;
                _hasInitialCamPose = true;
            }

            HideMarkerToRest();
        }

        private void Update()
        {
            if (Input.GetKeyDown(KeyCode.M))
                _followEgo = !_followEgo;

            if (targetMarker != null && targetMarker.gameObject.activeSelf &&
                driver != null && !driver.HasActiveMission && !driver.IsPlanning && driver.CurrentMetrics.goalReached)
            {
                HideMarkerToRest();
            }
        }

        private void LateUpdate()
        {
            if (_followEgo && minimapCamera != null && driver != null)
            {
                Vector3 cp = minimapCamera.transform.position;
                cp.x = driver.transform.position.x;
                cp.z = driver.transform.position.z;
                minimapCamera.transform.position = cp;
                ClampCamera();
            }
        }

        public void OnPointerDown(PointerEventData eventData)
        {
            if (eventData.button == PointerEventData.InputButton.Left)
                _dragged = false;
        }

        public void OnBeginDrag(PointerEventData eventData)
        {
            if (eventData.button == PointerEventData.InputButton.Left)
                _dragged = true;
        }

        public void OnDrag(PointerEventData eventData)
        {
            if (eventData.button != PointerEventData.InputButton.Left || minimapCamera == null || minimapRect == null)
                return;

            if (!RectTransformUtility.ScreenPointToLocalPointInRectangle(minimapRect, eventData.position - eventData.delta, eventData.pressEventCamera, out Vector2 pt0))
                return;
            if (!RectTransformUtility.ScreenPointToLocalPointInRectangle(minimapRect, eventData.position, eventData.pressEventCamera, out Vector2 pt1))
                return;

            Rect r = minimapRect.rect;
            Vector2 vp0 = new Vector2(Mathf.InverseLerp(r.xMin, r.xMax, pt0.x), Mathf.InverseLerp(r.yMin, r.yMax, pt0.y));
            Vector2 vp1 = new Vector2(Mathf.InverseLerp(r.xMin, r.xMax, pt1.x), Mathf.InverseLerp(r.yMin, r.yMax, pt1.y));

            float zPlane = minimapCamera.nearClipPlane;
            Vector3 w0 = minimapCamera.ViewportToWorldPoint(new Vector3(vp0.x, vp0.y, zPlane));
            Vector3 w1 = minimapCamera.ViewportToWorldPoint(new Vector3(vp1.x, vp1.y, zPlane));
            Vector3 delta = w1 - w0;
            delta.y = 0f;

            minimapCamera.transform.position -= delta;
            ClampCamera();
            _followEgo = false;
        }

        public void OnEndDrag(PointerEventData eventData)
        {
            // _dragged değeri OnPointerClick içinde tüketilir
        }

        public void OnScroll(PointerEventData eventData)
        {
            if (!enableScrollZoom || minimapCamera == null || !minimapCamera.orthographic || minimapRect == null)
                return;

            float scroll = eventData.scrollDelta.y;
            if (Mathf.Abs(scroll) < 0.01f) return;

            if (!RectTransformUtility.ScreenPointToLocalPointInRectangle(minimapRect, eventData.position, eventData.pressEventCamera, out Vector2 localPt))
                return;

            Rect r = minimapRect.rect;
            Vector2 vp = new Vector2(
                Mathf.InverseLerp(r.xMin, r.xMax, localPt.x),
                Mathf.InverseLerp(r.yMin, r.yMax, localPt.y));

            ZoomAtViewport(vp, scroll);
        }

        public void ZoomAtViewport(Vector2 vp, float scroll)
        {
            if (!enableScrollZoom || minimapCamera == null || !minimapCamera.orthographic || Mathf.Abs(scroll) < 0.01f)
                return;

            float zPlane = minimapCamera.nearClipPlane;
            Vector3 before = minimapCamera.ViewportToWorldPoint(new Vector3(vp.x, vp.y, zPlane));

            minimapCamera.orthographicSize = Mathf.Clamp(
                minimapCamera.orthographicSize - Mathf.Sign(scroll) * zoomStep,
                minOrthoSize,
                maxOrthoSize);

            Vector3 after = minimapCamera.ViewportToWorldPoint(new Vector3(vp.x, vp.y, zPlane));
            Vector3 shift = before - after;
            shift.y = 0f;

            minimapCamera.transform.position += shift;
            ClampCamera();
        }

        public void PanWorld(Vector3 deltaWorld)
        {
            if (minimapCamera == null) return;
            deltaWorld.y = 0f;
            minimapCamera.transform.position += deltaWorld;
            ClampCamera();
            _followEgo = false;
        }

        public void ResetMinimapView()
        {
            if (minimapCamera != null && _hasInitialCamPose)
            {
                minimapCamera.transform.position = _initialCamPos;
                if (minimapCamera.orthographic)
                    minimapCamera.orthographicSize = _initialOrthoSize;
            }
            _followEgo = false;
        }

        public void SetFollowEgo(bool follow)
        {
            _followEgo = follow;
        }

        private void ClampCamera()
        {
            if (minimapCamera == null || gridBuilder == null) return;
            Vector3 p = minimapCamera.transform.position;
            p.x = Mathf.Clamp(p.x, gridBuilder.worldOrigin.x, gridBuilder.worldOrigin.x + gridBuilder.gridSize.x);
            p.z = Mathf.Clamp(p.z, gridBuilder.worldOrigin.y, gridBuilder.worldOrigin.y + gridBuilder.gridSize.y);
            minimapCamera.transform.position = p;
        }

        public void OnPointerClick(PointerEventData eventData)
        {
            // Sağ tık: Aktif rotayı iptal et ve aracı güvenli şekilde durdur
            if (eventData.button == PointerEventData.InputButton.Right)
            {
                if (driver != null)
                    driver.CancelMission();
                HideMarkerToRest();
                return;
            }

            // Orta tık: Minimap görünümünü sıfırla
            if (eventData.button == PointerEventData.InputButton.Middle)
            {
                ResetMinimapView();
                return;
            }

            if (eventData.button != PointerEventData.InputButton.Left)
                return;

            if (_dragged)
            {
                _dragged = false;
                return;
            }

            TryHandleUIClick(eventData.position, eventData.pressEventCamera);
        }

        private void TryHandleUIClick(Vector2 screenPos, Camera uiEventCamera)
        {
            if (minimapCamera == null || driver == null || minimapRect == null)
                return;

            if (gridBuilder == null)
                gridBuilder = driver.gridBuilder;

            if (!RectTransformUtility.ScreenPointToLocalPointInRectangle(minimapRect, screenPos, uiEventCamera, out Vector2 localPt))
                return;

            Rect r = minimapRect.rect;
            Vector2 normViewport = new Vector2(
                Mathf.InverseLerp(r.xMin, r.xMax, localPt.x),
                Mathf.InverseLerp(r.yMin, r.yMax, localPt.y));

            if (normViewport.x < 0f || normViewport.x > 1f || normViewport.y < 0f || normViewport.y > 1f)
                return;

            Ray ray = minimapCamera.ViewportPointToRay(new Vector3(normViewport.x, normViewport.y, 0f));

            if (!TryGetClickWorldPoint(ray, out Vector3 rawWorldPoint))
                return;

            Vector3 finalTarget = rawWorldPoint;
            if (enableLaneNormalization)
            {
                finalTarget = NormalizeTargetToLaneCenter(rawWorldPoint, out bool validSpot);
                if (!validSpot)
                {
                    Debug.LogWarning("[Minimap] Tıklanan bölgede araca uygun yol/şerit bulunamadı.");
                    return;
                }
            }

            finalTarget.y = SampleGroundHeight(finalTarget);

            if (targetMarker != null)
            {
                targetMarker.position = finalTarget;
                targetMarker.gameObject.SetActive(true);
            }

            driver.SetDestination(finalTarget);
        }

        private bool TryGetClickWorldPoint(Ray ray, out Vector3 hitPoint)
        {
            if (Physics.Raycast(ray, out RaycastHit hit, 500f, groundMask, QueryTriggerInteraction.Ignore))
            {
                hitPoint = hit.point;
                return true;
            }

            float groundY = driver != null ? driver.transform.position.y : 0f;
            Plane groundPlane = new Plane(Vector3.up, new Vector3(0f, groundY, 0f));
            if (groundPlane.Raycast(ray, out float enter))
            {
                hitPoint = ray.GetPoint(enter);
                return true;
            }

            hitPoint = Vector3.zero;
            return false;
        }

        private Vector3 NormalizeTargetToLaneCenter(Vector3 rawWorld, out bool foundValid)
        {
            foundValid = false;
            if (gridBuilder == null || gridBuilder.WalkableFlat == null)
            {
                foundValid = true;
                return rawWorld;
            }

            if (gridBuilder.LaneTypes != null)
            {
                if (gridBuilder.TrySnapToLaneCenter(rawWorld, maxSnapSearchRadius, out Vector3 laneCentered))
                {
                    foundValid = true;
                    return laneCentered;
                }
                return rawWorld;
            }

            bool[] walkable = gridBuilder.WalkableFlat;
            int w = gridBuilder.Width;
            int h = gridBuilder.Height;
            Vector2 origin = gridBuilder.worldOrigin;
            float cell = gridBuilder.cellSize;

            Vector2 raw2D = new Vector2(rawWorld.x, rawWorld.z);
            if (!TrySnapToSafeWalkable(walkable, w, h, origin, cell, raw2D, out Vector2 safePos))
                return rawWorld;

            foundValid = true;

            const float maxScan = 16.0f;
            float bestWidth = float.PositiveInfinity;
            Vector2 bestPerp = Vector2.right;
            float bestDNeg = 0f;

            for (int i = 0; i < ScanDirs.Length; i++)
            {
                Vector2 dir = ScanDirs[i];
                float dPos = RaymarchWalkable(walkable, w, h, origin, cell, safePos, dir, maxScan);
                float dNeg = RaymarchWalkable(walkable, w, h, origin, cell, safePos, -dir, maxScan);
                float span = dPos + dNeg;

                if (span < bestWidth)
                {
                    bestWidth = span;
                    bestPerp = dir;
                    bestDNeg = dNeg;
                }
            }

            if (bestWidth > intersectionMaxWidth || bestWidth < 2.4f)
                return new Vector3(safePos.x, rawWorld.y, safePos.y);

            Vector2 curbNeg = safePos - bestPerp * bestDNeg;
            Vector2 aligned2D;

            if (bestWidth <= singleLaneMaxWidth)
            {
                aligned2D = curbNeg + bestPerp * (bestWidth * 0.5f);
            }
            else
            {
                Vector2 laneCenterA = curbNeg + bestPerp * (bestWidth * 0.26f);
                Vector2 laneCenterB = curbNeg + bestPerp * (bestWidth * 0.74f);

                float distA = Vector2.Distance(safePos, laneCenterA);
                float distB = Vector2.Distance(safePos, laneCenterB);

                if (Mathf.Abs(distA - distB) < 0.6f && driver != null)
                {
                    Vector2 roadTangent = new Vector2(-bestPerp.y, bestPerp.x);
                    Vector2 carFwd = new Vector2(driver.transform.forward.x, driver.transform.forward.z).normalized;
                    if (Vector2.Dot(roadTangent, carFwd) < 0f)
                        roadTangent = -roadTangent;

                    Vector2 rightSideDir = new Vector2(roadTangent.y, -roadTangent.x);
                    aligned2D = Vector2.Dot(laneCenterB - laneCenterA, rightSideDir) >= 0f ? laneCenterB : laneCenterA;
                }
                else
                {
                    aligned2D = distA <= distB ? laneCenterA : laneCenterB;
                }
            }

            if (HasClearanceFast(walkable, w, h, origin, cell, aligned2D, minCurbClearance * 0.85f))
                return new Vector3(aligned2D.x, rawWorld.y, aligned2D.y);

            return new Vector3(safePos.x, rawWorld.y, safePos.y);
        }

        private bool TrySnapToSafeWalkable(
            bool[] walkable, int w, int h, Vector2 origin, float cell, Vector2 target2D, out Vector2 snapped)
        {
            snapped = target2D;
            if (HasClearanceFast(walkable, w, h, origin, cell, target2D, minCurbClearance))
                return true;

            int centerGx = Mathf.FloorToInt((target2D.x - origin.x) / cell);
            int centerGy = Mathf.FloorToInt((target2D.y - origin.y) / cell);
            int maxCellRadius = Mathf.CeilToInt(maxSnapSearchRadius / cell);
            float maxSearchSq = maxSnapSearchRadius * maxSnapSearchRadius;

            float bestSafeDistSq = float.PositiveInfinity;
            Vector2 bestSafePos = target2D;
            bool foundSafe = false;

            float bestAnyDistSq = float.PositiveInfinity;
            Vector2 bestAnyPos = target2D;
            bool foundAny = false;

            for (int dx = -maxCellRadius; dx <= maxCellRadius; dx++)
            {
                int gx = centerGx + dx;
                if ((uint)gx >= (uint)w) continue;
                int col = gx * h;
                float wx = origin.x + (gx + 0.5f) * cell;

                for (int dy = -maxCellRadius; dy <= maxCellRadius; dy++)
                {
                    int gy = centerGy + dy;
                    if ((uint)gy >= (uint)h) continue;
                    if (!walkable[col + gy]) continue;

                    float wz = origin.y + (gy + 0.5f) * cell;
                    Vector2 cellWorld = new Vector2(wx, wz);
                    float dSq = (cellWorld - target2D).sqrMagnitude;
                    if (dSq > maxSearchSq) continue;

                    if (dSq < bestAnyDistSq)
                    {
                        bestAnyDistSq = dSq;
                        bestAnyPos = cellWorld;
                        foundAny = true;
                    }

                    if (dSq < bestSafeDistSq && HasClearanceFast(walkable, w, h, origin, cell, cellWorld, minCurbClearance))
                    {
                        bestSafeDistSq = dSq;
                        bestSafePos = cellWorld;
                        foundSafe = true;
                    }
                }
            }

            if (foundSafe)
            {
                snapped = bestSafePos;
                return true;
            }

            if (foundAny)
            {
                snapped = bestAnyPos;
                return true;
            }

            return false;
        }

        private bool HasClearanceFast(bool[] walkable, int w, int h, Vector2 origin, float cell, Vector2 pos, float clearanceMeters)
        {
            int centerGx = Mathf.FloorToInt((pos.x - origin.x) / cell);
            int centerGy = Mathf.FloorToInt((pos.y - origin.y) / cell);
            if ((uint)centerGx >= (uint)w || (uint)centerGy >= (uint)h)
                return false;

            int idx = centerGx * h + centerGy;
            if (!walkable[idx])
                return false;

            // Mesafe alanı hazırsa O(1) tek dizi erişimiyle kontrol et!
            if (gridBuilder != null && gridBuilder.ObstacleDistMeters != null)
            {
                float requiredObsDist = gridBuilder.vehicleHalfWidth + gridBuilder.planningWallMargin + clearanceMeters;
                return gridBuilder.ObstacleDistMeters[idx] >= requiredObsDist;
            }

            int rCells = Mathf.CeilToInt(clearanceMeters / cell);
            float rSq = clearanceMeters * clearanceMeters;

            for (int dx = -rCells; dx <= rCells; dx++)
            {
                int gx = centerGx + dx;
                if ((uint)gx >= (uint)w) return false;
                int col = gx * h;

                for (int dy = -rCells; dy <= rCells; dy++)
                {
                    int gy = centerGy + dy;
                    if ((uint)gy >= (uint)h) return false;

                    if ((dx * cell) * (dx * cell) + (dy * cell) * (dy * cell) > rSq)
                        continue;

                    if (!walkable[col + gy])
                        return false;
                }
            }

            return true;
        }

        private static float RaymarchWalkable(
            bool[] walkable, int w, int h, Vector2 origin, float cell, Vector2 start, Vector2 dir, float maxDist)
        {
            float step = Mathf.Max(0.2f, cell * 0.8f);
            for (float d = step; d <= maxDist; d += step)
            {
                Vector2 p = start + dir * d;
                int gx = Mathf.FloorToInt((p.x - origin.x) / cell);
                int gy = Mathf.FloorToInt((p.y - origin.y) / cell);
                if ((uint)gx >= (uint)w || (uint)gy >= (uint)h || !walkable[gx * h + gy])
                    return d;
            }
            return maxDist;
        }

        private float SampleGroundHeight(Vector3 pos)
        {
            if (Physics.Raycast(new Vector3(pos.x, 40f, pos.z), Vector3.down, out RaycastHit hit, 80f, groundMask, QueryTriggerInteraction.Ignore))
                return hit.point.y + 0.05f;

            return driver != null ? driver.transform.position.y + 0.05f : pos.y;
        }

        public void HideMarkerToRest()
        {
            if (targetMarker == null) return;

            if (markerRestTransform != null)
                targetMarker.position = markerRestTransform.position;

            targetMarker.gameObject.SetActive(false);
        }
    }
}

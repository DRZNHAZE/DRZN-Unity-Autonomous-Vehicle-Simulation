using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.SceneManagement;

namespace DRZN
{
    public class NavigationTelemetryHUD : MonoBehaviour
    {
        [Header("Referanslar")]
        public AutonomousDriver driver;
        public SensorFusionHub sensorHub;
        public VisionOccupancyMapper visionMapper;
        public ScenarioBenchmarkManager benchmarkManager;
        public Transform followCameraTransform;

        [Header("Görünüm & Konumlandırma Ayarları")]
        public KeyCode toggleKey = KeyCode.F1;
        public KeyCode resetSceneKey = KeyCode.F5;
        public bool showHUD = true;
        [Tooltip("Sol alttaki Minimap ile çakışmaması için paneli sağ üste hizalar")]
        public bool dockTopRight = true;
        public Rect panelRect = new Rect(16f, 16f, 445f, 565f);

        private struct CameraPreset
        {
            public string label;
            public Vector3 localPos;
            public Vector3 localEuler;
            public float nearClip;
            public bool isFps;
        }

        private GUIStyle _boxStyle;
        private GUIStyle _headerStyle;
        private GUIStyle _labelStyle;
        private GUIStyle _monoStyle;
        private GUIStyle _activeBtnStyle;
        private GUIStyle _normalBtnStyle;
        private GUIStyle _dangerBtnStyle;
        private Texture2D _bgTex;
        private Texture2D _activeBtnTex;
        private Texture2D _dangerBtnTex;
        private bool _stylesInitialized;

        private int _cameraModeIndex;
        private Camera _followCamera;
        private float _defaultNearClip = 0.3f;
        private CameraPreset[] _cameraPresets;
        private float _fpsYaw;
        private float _fpsPitch;

        private void Awake()
        {
            if (driver == null) driver = GetComponent<AutonomousDriver>();
            if (sensorHub == null) sensorHub = GetComponent<SensorFusionHub>();
            if (visionMapper == null) visionMapper = FindFirstObjectByType<VisionOccupancyMapper>();
            if (benchmarkManager == null) benchmarkManager = FindFirstObjectByType<ScenarioBenchmarkManager>();

            if (followCameraTransform == null)
            {
                Transform childCam = transform.Find("Main Camera");
                if (childCam != null)
                    followCameraTransform = childCam;
                else if (Camera.main != null && Camera.main.transform.IsChildOf(transform))
                    followCameraTransform = Camera.main.transform;
            }

            Vector3 defaultPos = new Vector3(0f, 5.21f, -8.10f);
            Vector3 defaultEuler = new Vector3(8.75f, 0f, 0f);
            if (followCameraTransform != null)
            {
                defaultPos = followCameraTransform.localPosition;
                defaultEuler = followCameraTransform.localEulerAngles;
                _followCamera = followCameraTransform.GetComponent<Camera>();
                if (_followCamera != null)
                    _defaultNearClip = _followCamera.nearClipPlane;
            }

            _cameraPresets = new[]
            {
                new CameraPreset { label = "Takip",        localPos = defaultPos,                      localEuler = defaultEuler,              nearClip = _defaultNearClip, isFps = false },
                new CameraPreset { label = "Yakın Takip",  localPos = new Vector3(0f, 2.9f, -5.6f),    localEuler = new Vector3(11f, 0f, 0f),  nearClip = _defaultNearClip, isFps = false },
                new CameraPreset { label = "Sürücü (FPS)", localPos = new Vector3(-0.42f, 1.22f, -0.08f), localEuler = new Vector3(4f, 0f, 0f), nearClip = 0.03f,           isFps = true },
                new CameraPreset { label = "Kaput",        localPos = new Vector3(0f, 1.48f, 0.72f),   localEuler = new Vector3(3.5f, 0f, 0f), nearClip = 0.05f,           isFps = false },
                new CameraPreset { label = "Arka Bakış",   localPos = new Vector3(0f, 2.6f, 3.2f),     localEuler = new Vector3(14f, 180f, 0f), nearClip = _defaultNearClip, isFps = false },
                new CameraPreset { label = "Yan",          localPos = new Vector3(6.5f, 2.2f, 0.3f),   localEuler = new Vector3(12f, -90f, 0f), nearClip = _defaultNearClip, isFps = false },
                new CameraPreset { label = "Kuşbakışı",    localPos = new Vector3(0f, 18f, -11.5f),   localEuler = new Vector3(52f, 0f, 0f),  nearClip = _defaultNearClip, isFps = false },
                new CameraPreset { label = "Tepeden",      localPos = new Vector3(0f, 38f, 0f),        localEuler = new Vector3(90f, 0f, 0f),  nearClip = _defaultNearClip, isFps = false }
            };
        }

        private void OnDestroy()
        {
            if (_bgTex != null) Destroy(_bgTex);
            if (_activeBtnTex != null) Destroy(_activeBtnTex);
            if (_dangerBtnTex != null) Destroy(_dangerBtnTex);
        }

        private void Update()
        {
            if (Input.GetKeyDown(toggleKey))
                showHUD = !showHUD;

            if (Input.GetKeyDown(resetSceneKey))
            {
                ResetActiveScene();
                return;
            }

            if (driver != null)
            {
                if (Input.GetKeyDown(KeyCode.Space))
                    driver.CancelMission();

                if (Input.GetKeyDown(KeyCode.R))
                    driver.TriggerManualReplan();

                if (Input.GetKeyDown(KeyCode.L))
                    driver.SetPathLineVisible(!driver.showPathLine);
            }

            if (Input.GetKeyDown(KeyCode.C))
            {
                bool shift = Input.GetKey(KeyCode.LeftShift) || Input.GetKey(KeyCode.RightShift);
                CycleCameraMode(shift ? -1 : 1);
            }

            if (_cameraPresets != null && _cameraModeIndex < _cameraPresets.Length && _cameraPresets[_cameraModeIndex].isFps)
            {
                bool overUi = EventSystem.current != null && EventSystem.current.IsPointerOverGameObject();
                if (Input.GetMouseButton(1) && !overUi)
                {
                    _fpsYaw = Mathf.Clamp(_fpsYaw + Input.GetAxis("Mouse X") * 2.2f, -110f, 110f);
                    _fpsPitch = Mathf.Clamp(_fpsPitch - Input.GetAxis("Mouse Y") * 2.2f, -35f, 45f);
                }
                else
                {
                    float ease = 4f * Time.unscaledDeltaTime * 30f;
                    _fpsYaw = Mathf.MoveTowards(_fpsYaw, 0f, Mathf.Max(0.1f, Mathf.Abs(_fpsYaw) * 4f * Time.unscaledDeltaTime + ease * 0.05f));
                    _fpsPitch = Mathf.MoveTowards(_fpsPitch, 0f, Mathf.Max(0.1f, Mathf.Abs(_fpsPitch) * 4f * Time.unscaledDeltaTime + ease * 0.05f));
                }
            }

            if (benchmarkManager != null)
            {
                if (Input.GetKeyDown(KeyCode.Alpha1)) benchmarkManager.LaunchScenario(0);
                if (Input.GetKeyDown(KeyCode.Alpha2)) benchmarkManager.LaunchScenario(1);
                if (Input.GetKeyDown(KeyCode.Alpha3)) benchmarkManager.LaunchScenario(2);
                if (Input.GetKeyDown(KeyCode.Alpha4)) benchmarkManager.LaunchScenario(3);
                if (Input.GetKeyDown(KeyCode.Alpha5)) benchmarkManager.LaunchScenario(4);
            }
        }

        private void LateUpdate()
        {
            if (followCameraTransform == null || _cameraPresets == null || _cameraModeIndex < 0 || _cameraModeIndex >= _cameraPresets.Length)
                return;

            if (_cameraPresets[_cameraModeIndex].isFps)
            {
                Quaternion baseRot = Quaternion.Euler(_cameraPresets[_cameraModeIndex].localEuler);
                followCameraTransform.localRotation = baseRot * Quaternion.Euler(_fpsPitch, _fpsYaw, 0f);
            }
        }

        private void CycleCameraMode(int step = 1)
        {
            if (_cameraPresets == null || _cameraPresets.Length == 0) return;
            int next = (_cameraModeIndex + step) % _cameraPresets.Length;
            if (next < 0) next += _cameraPresets.Length;
            SetCameraMode(next);
        }

        public void SetCameraMode(int i)
        {
            if (followCameraTransform == null || _cameraPresets == null || _cameraPresets.Length == 0) return;
            _cameraModeIndex = Mathf.Clamp(i, 0, _cameraPresets.Length - 1);
            CameraPreset preset = _cameraPresets[_cameraModeIndex];
            followCameraTransform.localPosition = preset.localPos;
            followCameraTransform.localRotation = Quaternion.Euler(preset.localEuler);
            if (_followCamera != null)
                _followCamera.nearClipPlane = preset.nearClip;

            _fpsYaw = 0f;
            _fpsPitch = 0f;
        }

        public void ResetActiveScene()
        {
            if (driver != null)
                driver.CancelMission();

            Time.timeScale = 1f;
            Scene active = SceneManager.GetActiveScene();
            Debug.Log($"[SİSTEM] Sahne sıfırlanıyor: {active.name}");

            if (active.buildIndex >= 0)
            {
                SceneManager.LoadScene(active.buildIndex);
            }
#if UNITY_EDITOR
            else if (!string.IsNullOrEmpty(active.path))
            {
                UnityEditor.SceneManagement.EditorSceneManager.LoadSceneInPlayMode(
                    active.path,
                    new LoadSceneParameters(LoadSceneMode.Single));
            }
#endif
            else
            {
                SceneManager.LoadScene(active.name);
            }
        }

        private void InitStyles()
        {
            if (_stylesInitialized && _bgTex != null && _activeBtnTex != null && _dangerBtnTex != null) return;

            _bgTex = new Texture2D(1, 1);
            _bgTex.SetPixel(0, 0, new Color(0.06f, 0.07f, 0.10f, 0.90f));
            _bgTex.Apply();

            _activeBtnTex = new Texture2D(1, 1);
            _activeBtnTex.SetPixel(0, 0, new Color(0.18f, 0.52f, 0.34f, 0.95f));
            _activeBtnTex.Apply();

            _dangerBtnTex = new Texture2D(1, 1);
            _dangerBtnTex.SetPixel(0, 0, new Color(0.72f, 0.20f, 0.20f, 0.95f));
            _dangerBtnTex.Apply();

            _boxStyle = new GUIStyle(GUI.skin.box)
            {
                normal = { background = _bgTex, textColor = Color.white },
                padding = new RectOffset(12, 12, 10, 10)
            };

            _headerStyle = new GUIStyle(GUI.skin.label)
            {
                fontSize = 13,
                fontStyle = FontStyle.Bold,
                normal = { textColor = new Color(0.95f, 0.76f, 0.36f) }
            };

            _labelStyle = new GUIStyle(GUI.skin.label)
            {
                fontSize = 11,
                richText = true,
                normal = { textColor = new Color(0.90f, 0.92f, 0.95f) }
            };

            _monoStyle = new GUIStyle(GUI.skin.label)
            {
                fontSize = 10,
                richText = true,
                wordWrap = true,
                normal = { textColor = new Color(0.76f, 0.81f, 0.87f) }
            };

            _normalBtnStyle = new GUIStyle(GUI.skin.button)
            {
                fontSize = 10,
                fontStyle = FontStyle.Bold
            };

            _activeBtnStyle = new GUIStyle(GUI.skin.button)
            {
                fontSize = 10,
                fontStyle = FontStyle.Bold,
                normal = { background = _activeBtnTex, textColor = Color.white },
                hover = { background = _activeBtnTex, textColor = Color.white }
            };

            _dangerBtnStyle = new GUIStyle(GUI.skin.button)
            {
                fontSize = 10,
                fontStyle = FontStyle.Bold,
                normal = { background = _dangerBtnTex, textColor = Color.white },
                hover = { background = _dangerBtnTex, textColor = Color.white },
                active = { background = _dangerBtnTex, textColor = Color.white }
            };

            _stylesInitialized = true;
        }

        private void OnGUI()
        {
            if (!showHUD) return;
            InitStyles();

            float width = Mathf.Min(panelRect.width, Screen.width - 24f);
            float height = Mathf.Min(panelRect.height, Screen.height - 24f);
            float x = dockTopRight ? Mathf.Max(12f, Screen.width - width - 16f) : panelRect.x;
            float y = panelRect.y;
            Rect activeRect = new Rect(x, y, width, height);

            if (driver == null)
            {
                GUI.Box(activeRect, GUIContent.none, _boxStyle);
                GUILayout.BeginArea(new Rect(activeRect.x + 12f, activeRect.y + 10f, activeRect.width - 24f, activeRect.height - 20f));
                GUILayout.Label("NavigationTelemetryHUD: AutonomousDriver bağlı değil.", _labelStyle);
                GUILayout.Space(6f);
                if (GUILayout.Button($"⟳ Sahneyi Sıfırla [{resetSceneKey}]", _dangerBtnStyle, GUILayout.Height(26f)))
                    ResetActiveScene();
                GUILayout.EndArea();
                return;
            }

            GUI.Box(activeRect, GUIContent.none, _boxStyle);
            GUILayout.BeginArea(new Rect(activeRect.x + 12f, activeRect.y + 10f, activeRect.width - 24f, activeRect.height - 20f));

            GUILayout.BeginHorizontal();
            GUILayout.Label($"DRZN OTONOM SİSTEMLER  [{toggleKey}]", _headerStyle);
            GUILayout.FlexibleSpace();
            if (GUILayout.Button($"⟳ Sıfırla [{resetSceneKey}]", _dangerBtnStyle, GUILayout.Width(86f), GUILayout.Height(19f)))
            {
                GUILayout.EndHorizontal();
                GUILayout.EndArea();
                ResetActiveScene();
                return;
            }
            if (GUILayout.Button(dockTopRight ? "◧ Sol" : "◨ Sağ", _normalBtnStyle, GUILayout.Width(48f), GUILayout.Height(19f)))
                dockTopRight = !dockTopRight;
            GUILayout.EndHorizontal();

            GUILayout.Space(2f);

            VelocityCommand cmd = driver.LastCommand;
            string reason = driver.IsPlanning
                ? "ASENKRON ROTA PLANLANIYOR..."
                : (string.IsNullOrEmpty(cmd.stateReason) ? "BEKLEMEDE" : cmd.stateReason);
            GUILayout.Label($"<b>Durum:</b> <color=#FFD166>{reason}</color>", _labelStyle);

            float speedMps = sensorHub != null ? sensorHub.CurrentState.currentSpeed : Mathf.Abs(cmd.linearV);
            float devMeters = driver.routeRecovery != null ? driver.routeRecovery.LastDeviationMeters : 0f;
            GUILayout.Label(
                $"<b>Hız:</b> {speedMps:F1} m/s ({speedMps * 3.6f:F0} km/h) | <b>Kalan:</b> {driver.RemainingRouteMeters:F1}m | <b>WP:</b> {driver.CurrentWaypointIndex}/{driver.TotalWaypoints} | <b>Sapma:</b> {devMeters:F2}m",
                _labelStyle);

            if (sensorHub != null)
            {
                PerceptionSnapshot snap = sensorHub.CurrentState;
                string ttcText = float.IsInfinity(snap.frontTTC) || snap.frontTTC > 20f ? "∞" : $"{snap.frontTTC:F2}s";
                string fwdText = float.IsInfinity(snap.forwardObstacleDist) || snap.forwardObstacleDist > 99f ? "∞" : $"{snap.forwardObstacleDist:F1}m";
                int pedCount = snap.dynamicObstacles != null ? snap.dynamicObstacles.Count : 0;
                int vehCount = sensorHub.TrackedVehicles != null ? sensorHub.TrackedVehicles.Count : 0;
                GUILayout.Label($"<b>Ön Engel:</b> {fwdText} | <b>TTC:</b> {ttcText} | <b>Trafik Araç:</b> {vehCount} | <b>Yaya:</b> {pedCount}", _labelStyle);
            }

            GUILayout.Space(3f);
            GUILayout.BeginHorizontal();
            DrawBoolBadge("Görev", driver.HasActiveMission, true);
            DrawBoolBadge("Acil Fren", cmd.emergencyStop, false);
            DrawBoolBadge("Stuck", driver.IsBlockedStuck, false);
            GUILayout.EndHorizontal();

            // Aktif Planlayıcı Seçimi (QoL)
            GUILayout.Space(4f);
            GUILayout.BeginHorizontal();
            GUILayout.Label("<b>Planlayıcı:</b>", _monoStyle, GUILayout.Width(64f));
            DrawPlannerModeButton("Hibrit A*", PlannerAlgorithmMode.HybridAStar);
            DrawPlannerModeButton("2D A*", PlannerAlgorithmMode.GridAStar);
            DrawPlannerModeButton("Dijkstra", PlannerAlgorithmMode.GridDijkstra);
            GUILayout.EndHorizontal();

            // Hızlı Kontrol Butonları (QoL)
            GUILayout.Space(3f);
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Durdur [Space]", _normalBtnStyle, GUILayout.Height(21f)))
                driver.CancelMission();
            if (GUILayout.Button("Planla [R]", _normalBtnStyle, GUILayout.Height(21f)))
                driver.TriggerManualReplan();
            if (GUILayout.Button($"Çizgi:{(driver.showPathLine ? "Açık" : "Kapalı")} [L]", _normalBtnStyle, GUILayout.Height(21f)))
                driver.SetPathLineVisible(!driver.showPathLine);
            if (followCameraTransform != null && _cameraPresets != null &&
                GUILayout.Button($"Kam:{_cameraPresets[_cameraModeIndex].label} [C]", _normalBtnStyle, GUILayout.Height(21f)))
                CycleCameraMode(1);
            GUILayout.EndHorizontal();

            // Şerit Durumu & P2 Güvenlik Metrikleri
            MissionMetrics m = driver.CurrentMetrics;
            if (m != null)
            {
                GUILayout.Space(5f);
                float laneErr = driver.CurrentLaneHeadingErrDeg;
                string errColor = laneErr > 100f ? "#FF6B6B" : "#6BCB77";
                GUILayout.Label(
                    $"<b>Şerit:</b> {driver.CurrentLaneType} | <b>Yön sapması:</b> <color={errColor}>{laneErr:F0}°</color> | <b>Ters yön:</b> {m.wrongWaySeconds:F1}s",
                    _monoStyle);

                string minClearTxt = float.IsInfinity(m.minClearanceObserved) ? "-" : $"{m.minClearanceObserved:F2}m";
                string colHex = m.collisionCount == 0 ? "#6BCB77" : "#FF6B6B";
                GUILayout.Label(
                    $"<b>[P2]</b> Çarpışma: <color={colHex}>{m.collisionCount}</color> | İhlal: {m.safetyViolationCount} | MinMesafe: {minClearTxt} | Replan: {m.replanCount} | Yol: {m.traveledMeters:F0}m | {m.elapsedSeconds:F1}s",
                    _monoStyle);
            }

            // P1 Algoritma Karşılaştırma Tablosu
            HybridPathPlanResult plan = driver.LastPlanResult;
            GUILayout.Space(5f);
            GUILayout.Label("<b>[P1] Algoritma Karşılaştırması (Çizim Süresi Hariç):</b>", _labelStyle);

            if (plan == null)
            {
                GUILayout.Label("<color=#9AA5B1>Minimap: sol tık hedef, sürükle gezin, tekerlek zoom, orta tık sıfırla, sağ tık iptal, M takip</color>", _monoStyle);
            }
            else
            {
                if (plan.p1Comparisons != null && plan.p1Comparisons.Count > 0)
                {
                    for (int i = 0; i < plan.p1Comparisons.Count; i++)
                    {
                        var c = plan.p1Comparisons[i];
                        string cCol = c.success ? "#6BCB77" : "#FF6B6B";
                        GUILayout.Label(
                            $"<color={cCol}>• {c.algorithmName}:</color> <b>{c.computationTimeMs:F2} ms</b> | Düğüm: {c.expandedNodes} | Yol: {c.pathLengthMeters:F1}m",
                            _monoStyle);
                    }
                }
                else
                {
                    GUILayout.Label("<color=#FFD166>P1 karşılaştırması hesaplanıyor...</color>", _monoStyle);
                }

                if (!string.IsNullOrEmpty(plan.statusMessage))
                    GUILayout.Label($"<i>{plan.statusMessage}</i>", _monoStyle);
            }

            // P3 Görüntü İşleme Maskesi & IoU
            if (visionMapper != null)
            {
                GUILayout.Space(5f);
                GUILayout.BeginHorizontal();
                GUILayout.BeginVertical();
                GUILayout.Label($"<b>[P3 Vision]</b> Maske IoU: <color=#6BCB77>{visionMapper.LastComputedIoU:P1}</color> | Gürültü: {visionMapper.syntheticGaussianNoise:F2}", _monoStyle);
                if (GUILayout.Button("P3 Görüntü Analizi Çalıştır", _normalBtnStyle, GUILayout.Width(165f), GUILayout.Height(20f)))
                {
                    float iou = visionMapper.ProcessTopDownVision(driver.CurrentMetrics != null ? driver.CurrentMetrics.randomSeed : 101);
                    if (driver.CurrentMetrics != null)
                        driver.CurrentMetrics.visionMaskIoU = iou;
                }
                GUILayout.EndVertical();

                if (visionMapper.SegmentationOverlayTexture != null)
                    GUILayout.Box(visionMapper.SegmentationOverlayTexture, GUILayout.Width(54f), GUILayout.Height(54f));
                GUILayout.EndHorizontal();
            }

            // Senaryo & CSV Rapor Dışa Aktarım Butonları
            if (benchmarkManager != null)
            {
                GUILayout.Space(5f);
                GUILayout.BeginHorizontal();
                for (int i = 0; i < Mathf.Min(5, benchmarkManager.scenarios.Count); i++)
                {
                    GUIStyle sStyle = benchmarkManager.ActiveScenarioIndex == i ? _activeBtnStyle : _normalBtnStyle;
                    if (GUILayout.Button($"S{i + 1}", sStyle, GUILayout.Height(22f)))
                        benchmarkManager.LaunchScenario(i);
                }
                if (GUILayout.Button("CSV Rapor", _normalBtnStyle, GUILayout.Height(22f)))
                    benchmarkManager.ExportQuantitativeReportsToCsv();
                GUILayout.EndHorizontal();

                if (!string.IsNullOrEmpty(benchmarkManager.LastExportFilePath))
                    GUILayout.Label($"<color=#6BCB77>CSV: {System.IO.Path.GetFileName(benchmarkManager.LastExportFilePath)}</color>", _monoStyle);
            }

            GUILayout.EndArea();
        }

        private void DrawPlannerModeButton(string label, PlannerAlgorithmMode mode)
        {
            bool isSelected = driver.activePlannerMode == mode;
            if (GUILayout.Button(label, isSelected ? _activeBtnStyle : _normalBtnStyle, GUILayout.Height(20f)))
            {
                if (!isSelected)
                {
                    driver.activePlannerMode = mode;
                    if (driver.HasActiveMission)
                        driver.TriggerManualReplan();
                }
            }
        }

        private void DrawBoolBadge(string title, bool value, bool positiveIsGood)
        {
            string stateLabel = value ? "AÇIK" : "KAPALI";
            bool isGood = positiveIsGood ? value : !value;
            string hexColor = isGood ? "#6BCB77" : (value ? "#FF6B6B" : "#9AA5B1");
            GUILayout.Label($"{title}: <color={hexColor}><b>[{stateLabel}]</b></color>", _monoStyle, GUILayout.ExpandWidth(true));
        }
    }
}

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

namespace DRZN
{
    [Serializable]
    public class TestScenarioPreset
    {
        public string scenarioName;
        public int seed;
        public Vector3 startWorldPos;
        public float startYawDeg;
        public Vector3 goalWorldPos;
        public DynamicBehaviorType obstacleBehavior;
        public float visionNoiseLevel;
    }

    [DefaultExecutionOrder(100)]
    public class ScenarioBenchmarkManager : MonoBehaviour
    {
        [Header("Referanslar")]
        public AutonomousDriver driver;
        public VehicleKinematics kinematics;
        public GridMapBuilder gridBuilder;
        public VisionOccupancyMapper visionMapper;
        public Transform targetMarker;

        [Header("P1/P2/P3 Test Senaryoları (En Az 5 Senaryo)")]
        public List<TestScenarioPreset> scenarios = new List<TestScenarioPreset>();

        public List<MissionMetrics> CompletedReports { get; } = new List<MissionMetrics>();
        public string LastExportFilePath { get; private set; }
        public int ActiveScenarioIndex { get; private set; } = -1;

        private DynamicObstacleAgent[] _dynamicAgents;

        private void Awake()
        {
            _dynamicAgents = FindObjectsByType<DynamicObstacleAgent>(FindObjectsSortMode.None);
            if (gridBuilder == null) gridBuilder = GetComponent<GridMapBuilder>();
            if (visionMapper == null) visionMapper = GetComponent<VisionOccupancyMapper>();

            if (scenarios.Count == 0)
                PopulateDefaultScenarios();
        }

        private void PopulateDefaultScenarios()
        {
            float baseY = driver != null ? driver.transform.position.y : 0f;

            // S1: Doğu caddesi (Batı yönü) -> Karşı şerit (Doğu yönü) — Z_Center U dönüşü
            Vector3 s1Start = SnapStartIfPossible(new Vector3(96.0f, baseY, 2.63f));
            Vector3 s1Goal = SnapGoalIfPossible(new Vector3(62.0f, baseY, -2.63f));

            // S2: Güney caddesi (Kuzey yönü) -> Kuzey caddesi — 4-yol kavşak düz geçiş ve çapraz trafik
            Vector3 s2Start = SnapStartIfPossible(new Vector3(2.63f, baseY, -48.0f));
            Vector3 s2Goal = SnapGoalIfPossible(new Vector3(2.63f, baseY, 48.0f));

            // S3: Batı caddesi (Doğu yönü) -> Kuzey caddesi — Kavşaktan sola dönüş ve ani durma
            Vector3 s3Start = SnapStartIfPossible(new Vector3(-62.0f, baseY, -2.63f));
            Vector3 s3Goal = SnapGoalIfPossible(new Vector3(2.63f, baseY, 46.0f));

            // S4: Kuzey caddesi (Güney yönü) -> Doğu caddesi — Görüntü gürültüsü testi (P3)
            Vector3 s4Start = SnapStartIfPossible(new Vector3(-2.63f, baseY, 48.0f));
            Vector3 s4Goal = SnapGoalIfPossible(new Vector3(62.0f, baseY, -2.63f));

            // S5: Güney-Batı caddesi -> Doğu caddesi — Uzun çoklu kavşak rotası ve akan trafik
            Vector3 s5Start = SnapStartIfPossible(new Vector3(-55.0f, baseY, -60.5f));
            Vector3 s5Goal = SnapGoalIfPossible(new Vector3(55.0f, baseY, 2.63f));

            scenarios.Add(new TestScenarioPreset
            {
                scenarioName = "S1_DoguBati_KarsiSerit_U_Donusu",
                seed = 1001,
                startWorldPos = s1Start,
                startYawDeg = 270f,
                goalWorldPos = s1Goal,
                obstacleBehavior = DynamicBehaviorType.CorridorPatrol,
                visionNoiseLevel = 0f
            });
            scenarios.Add(new TestScenarioPreset
            {
                scenarioName = "S2_GuneyKuzey_Kavsak_Ve_Sollama",
                seed = 2002,
                startWorldPos = s2Start,
                startYawDeg = 0f,
                goalWorldPos = s2Goal,
                obstacleBehavior = DynamicBehaviorType.Crossing,
                visionNoiseLevel = 0.05f
            });
            scenarios.Add(new TestScenarioPreset
            {
                scenarioName = "S3_BatiKuzey_Kavsak_SolaDonus",
                seed = 3003,
                startWorldPos = s3Start,
                startYawDeg = 90f,
                goalWorldPos = s3Goal,
                obstacleBehavior = DynamicBehaviorType.SuddenStop,
                visionNoiseLevel = 0.10f
            });
            scenarios.Add(new TestScenarioPreset
            {
                scenarioName = "S4_KuzeyDogu_GoruntuGurultu_P3",
                seed = 4004,
                startWorldPos = s4Start,
                startYawDeg = 180f,
                goalWorldPos = s4Goal,
                obstacleBehavior = DynamicBehaviorType.Crossing,
                visionNoiseLevel = 0.20f
            });
            scenarios.Add(new TestScenarioPreset
            {
                scenarioName = "S5_CevreYolu_UzunRota_Ve_Trafik",
                seed = 5005,
                startWorldPos = s5Start,
                startYawDeg = 90f,
                goalWorldPos = s5Goal,
                obstacleBehavior = DynamicBehaviorType.HeadOn,
                visionNoiseLevel = 0.08f
            });
        }

        private Vector3 SnapStartIfPossible(Vector3 candidate)
        {
            if (gridBuilder != null && gridBuilder.TrySnapToLaneCenter(candidate, 8.0f, out Vector3 snapped))
                return snapped;
            return candidate;
        }

        private Vector3 SnapGoalIfPossible(Vector3 candidate)
        {
            if (gridBuilder != null && gridBuilder.TrySnapToLaneCenter(candidate, 8.0f, out Vector3 snapped))
                return snapped;
            if (gridBuilder != null && gridBuilder.TrySnapToNearestWalkable(candidate, 8.0f, out _, out Vector3 walkable))
                return walkable;
            return candidate;
        }

        public void LaunchScenario(int index)
        {
            if (index < 0 || index >= scenarios.Count || driver == null) return;
            ActiveScenarioIndex = index;
            TestScenarioPreset preset = scenarios[index];

            if (driver.CurrentMetrics != null && driver.CurrentMetrics.elapsedSeconds > 0.5f && !CompletedReports.Contains(driver.CurrentMetrics))
                CompletedReports.Add(driver.CurrentMetrics);

            driver.CancelMission();

            Quaternion startRot = Quaternion.Euler(0f, preset.startYawDeg, 0f);
            if (kinematics != null)
                kinematics.Teleport(preset.startWorldPos, startRot);
            else
                driver.transform.SetPositionAndRotation(preset.startWorldPos, startRot);

            Physics.SyncTransforms();

            if (_dynamicAgents != null)
            {
                for (int i = 0; i < _dynamicAgents.Length; i++)
                {
                    if (_dynamicAgents[i] == null) continue;
                    _dynamicAgents[i].behavior = preset.obstacleBehavior;
                    _dynamicAgents[i].ResetWithSeed(preset.seed);
                }
            }

            float iou = 1f;
            if (visionMapper != null)
            {
                visionMapper.syntheticGaussianNoise = preset.visionNoiseLevel;
                iou = visionMapper.ProcessTopDownVision(preset.seed);
            }

            driver.ResetMetrics(preset.scenarioName, preset.seed);
            driver.CurrentMetrics.visionMaskIoU = iou;

            if (targetMarker != null)
            {
                bool inBounds = gridBuilder == null || gridBuilder.IsInBounds(preset.goalWorldPos);
                if (inBounds)
                {
                    targetMarker.position = preset.goalWorldPos + Vector3.up * 0.05f;
                    targetMarker.gameObject.SetActive(true);
                }
                else
                {
                    targetMarker.gameObject.SetActive(false);
                }
            }

            driver.SetDestination(preset.goalWorldPos);
        }

        public string ExportQuantitativeReportsToCsv()
        {
            if (driver != null)
            {
                driver.WaitForPendingBenchmarkIfAny(500);
                if (driver.CurrentMetrics != null && !CompletedReports.Contains(driver.CurrentMetrics))
                    CompletedReports.Add(driver.CurrentMetrics);
            }

            StringBuilder sb = new StringBuilder();
            sb.AppendLine("Scenario,Seed,GoalReached,Collisions,SafetyViolations,EmergencyStops,Replans,MinClearanceM,ElapsedSec,TraveledM,VisionIoU,PlanTimeMs,ExpandedNodes,WrongWaySec");

            foreach (var m in CompletedReports)
            {
                sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                    "{0},{1},{2},{3},{4},{5},{6},{7:F2},{8:F2},{9:F2},{10:F3},{11:F2},{12},{13:F2}",
                    m.scenarioName, m.randomSeed, m.goalReached, m.collisionCount, m.safetyViolationCount,
                    m.emergencyStopCount, m.replanCount,
                    float.IsInfinity(m.minClearanceObserved) ? -1f : m.minClearanceObserved,
                    m.elapsedSeconds, m.traveledMeters, m.visionMaskIoU, m.lastPlanTimeMs, m.lastExpandedNodes, m.wrongWaySeconds));
            }

            if (driver != null && driver.LastPlanResult != null && driver.LastPlanResult.p1Comparisons != null)
            {
                sb.AppendLine();
                sb.AppendLine("P1_Algorithm,Success,PathLengthM,PathCost,ExpandedNodes,ComputeTimeMs,Note");
                foreach (var c in driver.LastPlanResult.p1Comparisons)
                {
                    sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                        "{0},{1},{2:F2},{3:F2},{4},{5:F3},\"{6}\"",
                        c.algorithmName, c.success, c.pathLengthMeters, c.pathCost, c.expandedNodes, c.computationTimeMs, c.note));
                }
            }

            string path = Path.Combine(Application.persistentDataPath, $"DRZN_Otonom_Rapor_{DateTime.Now:yyyyMMdd_HHmmss}.csv");
            File.WriteAllText(path, sb.ToString(), Encoding.UTF8);
            LastExportFilePath = path;
            Debug.Log($"[RAPOR DIŞA AKTARILDI] {path}");
            return path;
        }
    }
}

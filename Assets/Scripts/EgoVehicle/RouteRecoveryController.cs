using System.Collections.Generic;
using UnityEngine;

namespace DRZN
{
    public class RouteRecoveryController : MonoBehaviour
    {
        [Header("Rota Kurtarma Ayarları")]
        public bool enableRouteRecovery = true;
        [Tooltip("Rotaya olan mesafe bu değeri aşınca sapma sayacı başlar (m)")]
        public float maxDeviationMeters = 4.6f;
        [Tooltip("Rotadan uzak kalındığında yeni rota hesaplanacak süre (sn)")]
        public float deviationTriggerSeconds = 1.35f;
        [Tooltip("Ardışık rota kurtarmaları arası bekleme süresi (sn)")]
        public float recoveryCooldownSeconds = 2.5f;
        [Tooltip("Hedefe bu mesafeden yakınsa yeni rota tetiklenmez (m)")]
        public float minGoalDistance = 7.5f;

        [Header("Referanslar")]
        public AutonomousDriver driver;

        public float LastDeviationMeters { get; private set; }

        private float _deviationTimer;
        private float _cooldownTimer;

        private void Awake()
        {
            if (driver == null)
                driver = GetComponent<AutonomousDriver>();
        }

        public void ResetTimers()
        {
            _deviationTimer = 0f;
            _cooldownTimer = 0f;
            LastDeviationMeters = 0f;
        }

        public bool ShouldRecoverRoute(
            Vector2 egoPos2D,
            IReadOnlyList<PathWaypoint> activePath,
            Vector3 destinationWorld,
            bool hasActiveMission,
            bool isPlanning,
            bool isBusyOrRecovering,
            float dt,
            int hintWaypointIndex = 0,
            bool isDynamicAvoiding = false)
        {
            if (_cooldownTimer > 0f)
                _cooldownTimer = Mathf.Max(0f, _cooldownTimer - dt);

            if (!enableRouteRecovery || !hasActiveMission || isPlanning || activePath == null || activePath.Count == 0)
            {
                _deviationTimer = 0f;
                LastDeviationMeters = 0f;
                return false;
            }

            float distToRoute = DistanceToPath2D(egoPos2D, activePath, hintWaypointIndex);
            LastDeviationMeters = distToRoute;

            if (isBusyOrRecovering)
            {
                _deviationTimer = Mathf.Max(0f, _deviationTimer - dt * 1.5f);
                return false;
            }

            Vector2 goal2D = new Vector2(destinationWorld.x, destinationWorld.z);
            if (Vector2.Distance(egoPos2D, goal2D) < minGoalDistance)
            {
                _deviationTimer = 0f;
                return false;
            }

            float effectiveThreshold = isDynamicAvoiding ? maxDeviationMeters + 2.5f : maxDeviationMeters;

            if (distToRoute > effectiveThreshold)
            {
                _deviationTimer += dt;
                if (_deviationTimer >= deviationTriggerSeconds && _cooldownTimer <= 0f)
                {
                    _deviationTimer = 0f;
                    _cooldownTimer = recoveryCooldownSeconds;
                    return true;
                }
            }
            else
            {
                _deviationTimer = Mathf.Max(0f, _deviationTimer - dt * 2f);
            }

            return false;
        }

        private static float DistanceToPath2D(Vector2 point, IReadOnlyList<PathWaypoint> path, int hintIdx)
        {
            int count = path.Count;
            if (count == 1)
            {
                Vector2 single = new Vector2(path[0].position.x, path[0].position.z);
                return Vector2.Distance(point, single);
            }

            float minSq = float.PositiveInfinity;

            int winStart = Mathf.Max(0, hintIdx - 4);
            int winEnd = Mathf.Min(count - 2, hintIdx + 12);
            for (int i = winStart; i <= winEnd; i++)
            {
                Vector2 a = new Vector2(path[i].position.x, path[i].position.z);
                Vector2 b = new Vector2(path[i + 1].position.x, path[i + 1].position.z);
                float dSq = SegmentPointDistSq(point, a, b);
                if (dSq < minSq)
                    minSq = dSq;
            }

            if (minSq <= 4.0f)
                return Mathf.Sqrt(minSq);

            for (int i = 0; i < count - 1; i++)
            {
                if (i >= winStart && i <= winEnd) continue;
                Vector2 a = new Vector2(path[i].position.x, path[i].position.z);
                Vector2 b = new Vector2(path[i + 1].position.x, path[i + 1].position.z);
                float dSq = SegmentPointDistSq(point, a, b);
                if (dSq < minSq)
                    minSq = dSq;
            }

            return Mathf.Sqrt(minSq);
        }

        private static float SegmentPointDistSq(Vector2 p, Vector2 a, Vector2 b)
        {
            Vector2 ab = b - a;
            float lenSq = ab.sqrMagnitude;
            if (lenSq < 0.000001f)
                return (p - a).sqrMagnitude;

            float t = Mathf.Clamp01(Vector2.Dot(p - a, ab) / lenSq);
            Vector2 proj = a + ab * t;
            return (p - proj).sqrMagnitude;
        }
    }
}

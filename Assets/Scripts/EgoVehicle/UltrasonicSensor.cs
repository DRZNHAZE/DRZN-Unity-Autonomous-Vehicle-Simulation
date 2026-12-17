using UnityEngine;

namespace DRZN
{
    public class UltrasonicSensor : BaseSensor
    {
        [Header("Ultrasonik Parametreler")]
        public float maxRange = 3.0f;
        public float triggerDistance = 0.95f;
        [Range(10f, 60f)]
        public float coneAngleDeg = 34f;
        [Range(1, 3)]
        public int coneRings = 2;
        public int raysPerRing = 6;

        public bool HasHit { get; private set; }
        public float Distance { get; private set; }
        public bool IsTriggered { get; private set; }
        public Vector3 HitPoint { get; private set; }
        public Collider HitCollider { get; private set; }

        private Transform _vehicleRoot;

        public override void Scan(float dt)
        {
            if (_vehicleRoot == null)
                _vehicleRoot = transform.root;

            LayerMask activeMask = detectionMask.value != 0
                ? detectionMask
                : ~LayerMask.GetMask("Ground", "Ignore Raycast");

            Vector3 origin = transform.position;
            Vector3 forward = transform.forward;
            Vector3 up = transform.up;
            Vector3 right = transform.right;

            float closestDist = float.PositiveInfinity;
            Vector3 closestPoint = origin + forward * maxRange;
            Collider closestCol = null;

            // 1. Merkez eksen ışını
            CheckRay(origin, forward, activeMask, ref closestDist, ref closestPoint, ref closestCol);

            // 2. Koni halkaları (yayılım açısı taraması)
            float halfAngleRad = (coneAngleDeg * 0.5f) * Mathf.Deg2Rad;
            for (int r = 1; r <= coneRings; r++)
            {
                float ringRatio = (float)r / coneRings;
                float tiltRad = halfAngleRad * ringRatio;
                float sinTilt = Mathf.Sin(tiltRad);
                float cosTilt = Mathf.Cos(tiltRad);

                int count = Mathf.Max(4, raysPerRing * r);
                for (int i = 0; i < count; i++)
                {
                    float az = (2f * Mathf.PI * i) / count;
                    Vector3 radial = right * Mathf.Cos(az) + up * Mathf.Sin(az);
                    Vector3 dir = (forward * cosTilt + radial * sinTilt).normalized;

                    CheckRay(origin, dir, activeMask, ref closestDist, ref closestPoint, ref closestCol);
                }
            }

            if (closestCol != null)
            {
                HasHit = true;
                Distance = closestDist;
                HitPoint = closestPoint;
                HitCollider = closestCol;
                IsTriggered = closestDist <= triggerDistance;
            }
            else
            {
                HasHit = false;
                Distance = maxRange;
                HitPoint = origin + forward * maxRange;
                HitCollider = null;
                IsTriggered = false;
            }
        }

        private void CheckRay(
            Vector3 origin, Vector3 dir, LayerMask mask,
            ref float closestDist, ref Vector3 closestPoint, ref Collider closestCol)
        {
            if (!Physics.Raycast(origin, dir, out RaycastHit hit, maxRange, mask, QueryTriggerInteraction.Ignore))
                return;

            // Aracın kendi tampon/gövde collider'ını yoksay
            if (_vehicleRoot != null && hit.transform.root == _vehicleRoot)
                return;

            if (hit.distance < closestDist)
            {
                closestDist = hit.distance;
                closestPoint = hit.point;
                closestCol = hit.collider;
            }
        }

        private void OnDrawGizmos()
        {
            if (!drawGizmos) return;

            Vector3 origin = transform.position;
            Vector3 forward = transform.forward;
            Vector3 up = transform.up;
            Vector3 right = transform.right;

            float drawLen = HasHit ? Distance : maxRange;
            float halfAngleRad = (coneAngleDeg * 0.5f) * Mathf.Deg2Rad;
            float radius = Mathf.Tan(halfAngleRad) * drawLen;
            Vector3 endCenter = origin + forward * drawLen;

            Gizmos.color = IsTriggered
                ? new Color(1f, 0.2f, 0.2f, 0.85f)
                : (HasHit ? Color.yellow : new Color(0.2f, 0.8f, 1f, 0.30f));

            const int segments = 16;
            Vector3 prevPt = endCenter + right * radius;
            for (int i = 1; i <= segments; i++)
            {
                float a = (2f * Mathf.PI * i) / segments;
                Vector3 pt = endCenter + (right * Mathf.Cos(a) + up * Mathf.Sin(a)) * radius;
                Gizmos.DrawLine(prevPt, pt);
                if (i % 4 == 0)
                    Gizmos.DrawLine(origin, pt);
                prevPt = pt;
            }

            if (HasHit)
            {
                Gizmos.color = Color.red;
                Gizmos.DrawSphere(HitPoint, 0.08f);
            }
        }
    }
}
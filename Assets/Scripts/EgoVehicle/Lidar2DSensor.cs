using UnityEngine;

namespace DRZN
{
    public struct LidarRayHit
    {
        public float angleDeg;
        public float distance;
        public Vector3 worldPoint;
        public Collider collider;
        public bool hit;
        public bool isDynamic;
    }

    public class Lidar2DSensor : BaseSensor
    {
        [Header("2D LiDAR Parametreleri")]
        public float maxRange = 25f;
        public float fieldOfView = 270f;
        public int rayCount = 91;

        public LidarRayHit[] Hits { get; private set; }

        private int _dynamicLayer;
        private Transform _vehicleRoot;
        private Vector3[] _cachedLocalDirs;
        private float[] _cachedAnglesDeg;
        private float _cachedFov = -1f;
        private int _cachedRayCount = -1;

        private void Awake()
        {
            _dynamicLayer = LayerMask.NameToLayer("DynamicObstacle");
            _vehicleRoot = transform.root;
            RebuildRayTableIfNeeded();
        }

        private void RebuildRayTableIfNeeded()
        {
            int count = Mathf.Max(2, rayCount);
            if (Hits != null && Hits.Length == count && _cachedLocalDirs != null &&
                _cachedRayCount == count && Mathf.Approximately(_cachedFov, fieldOfView))
            {
                return;
            }

            Hits = new LidarRayHit[count];
            _cachedLocalDirs = new Vector3[count];
            _cachedAnglesDeg = new float[count];
            _cachedRayCount = count;
            _cachedFov = fieldOfView;

            float startAngle = -fieldOfView * 0.5f;
            float step = count > 1 ? fieldOfView / (count - 1) : 0f;
            for (int i = 0; i < count; i++)
            {
                float ang = startAngle + step * i;
                float rad = ang * Mathf.Deg2Rad;
                _cachedAnglesDeg[i] = ang;
                _cachedLocalDirs[i] = new Vector3(Mathf.Sin(rad), 0f, Mathf.Cos(rad));
            }
        }

        public override void Scan(float dt)
        {
            RebuildRayTableIfNeeded();
            if (_vehicleRoot == null)
                _vehicleRoot = transform.root;

            Vector3 origin = transform.position;
            Quaternion baseRot = transform.rotation;
            int count = _cachedRayCount;

            for (int i = 0; i < count; i++)
            {
                float currentAngle = _cachedAnglesDeg[i];
                Vector3 dir = baseRot * _cachedLocalDirs[i];

                if (Physics.Raycast(origin, dir, out RaycastHit hitInfo, maxRange, detectionMask, QueryTriggerInteraction.Ignore) &&
                    hitInfo.transform.root != _vehicleRoot)
                {
                    Collider col = hitInfo.collider;
                    Hits[i] = new LidarRayHit
                    {
                        angleDeg = currentAngle,
                        distance = hitInfo.distance,
                        worldPoint = hitInfo.point,
                        collider = col,
                        hit = true,
                        isDynamic = col != null && col.gameObject.layer == _dynamicLayer
                    };
                }
                else
                {
                    Hits[i] = new LidarRayHit
                    {
                        angleDeg = currentAngle,
                        distance = maxRange,
                        worldPoint = origin + dir * maxRange,
                        collider = null,
                        hit = false,
                        isDynamic = false
                    };
                }
            }
        }

        private void OnDrawGizmos()
        {
            if (!drawGizmos || Hits == null) return;
            Vector3 origin = transform.position;
            for (int i = 0; i < Hits.Length; i++)
            {
                LidarRayHit h = Hits[i];
                Gizmos.color = h.hit ? (h.isDynamic ? Color.red : new Color(1f, 0.55f, 0f, 0.5f)) : new Color(0f, 1f, 0f, 0.08f);
                Gizmos.DrawLine(origin, h.worldPoint);
            }
        }
    }
}

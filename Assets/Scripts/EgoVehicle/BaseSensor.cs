using UnityEngine;

namespace DRZN
{
    public abstract class BaseSensor : MonoBehaviour
    {
        [Header("Genel Sensör Ayarları")]
        public bool isActive = true;
        [Range(1f, 60f)] public float updateRateHz = 20f;
        public LayerMask detectionMask;
        public bool drawGizmos = true;

        private float _accumulator;

        public void TickSensor(float dt)
        {
            if (!isActive || !enabled) return;

            float interval = 1f / Mathf.Max(1f, updateRateHz);
            _accumulator += dt;
            if (_accumulator >= interval)
            {
                Scan(_accumulator);
                _accumulator = 0f;
            }
        }

        public abstract void Scan(float dt);
    }
}
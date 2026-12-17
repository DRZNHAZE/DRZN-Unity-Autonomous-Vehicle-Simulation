using UnityEngine;

namespace DRZN
{
    [RequireComponent(typeof(Rigidbody))]
    public class VehicleKinematics : MonoBehaviour
    {
        public float maxLinearAccel = 8.0f;
        public float maxLinearDecel = 14.0f;
        public float maxAngularAccel = 16.0f;
        public float wheelbase = 3.1f;

        [Header("Arka Aks Referansı (Bisiklet / Ackermann Pivotu)")]
        public Transform rearAxlePivot;

        [Header("Görsel Tekerlek ve Direksiyon Animasyonu")]
        public bool animateVisualParts = true;
        public float wheelRadius = 0.36f;

        public float CurrentLinearVelocity { get; private set; }
        public float CurrentAngularVelocity { get; private set; }
        public float CurrentSteerAngleDeg { get; private set; }

        private Rigidbody _rb;
        private float _rearAxleLocalZ = -1.50f;

        private Transform _wheelFL;
        private Transform _wheelFR;
        private Transform _wheelRL;
        private Transform _wheelRR;
        private Transform _steeringWheel;
        private Quaternion _steeringBaseLocalRot;
        private float _wheelSpinDeg;

        private void Awake()
        {
            _rb = GetComponent<Rigidbody>();
            _rb.isKinematic = true;
            _rb.interpolation = RigidbodyInterpolation.Interpolate;

            if (rearAxlePivot == null && TryGetComponent(out SensorFusionHub hub) && hub.rearAxleOrigin != null)
                rearAxlePivot = hub.rearAxleOrigin;

            if (rearAxlePivot == null)
            {
                Transform sensors = transform.Find("Sensors");
                if (sensors != null)
                    rearAxlePivot = sensors.Find("Odometry_RearAxle");
            }

            if (rearAxlePivot != null && rearAxlePivot != transform)
                _rearAxleLocalZ = transform.InverseTransformPoint(rearAxlePivot.position).z;
            else
                _rearAxleLocalZ = 0f;

            CacheVisualParts();
        }

        private void CacheVisualParts()
        {
            Transform parts = transform.Find("Car_Parts");
            if (parts == null) return;

            _wheelFL = parts.Find("Wheel_FL");
            _wheelFR = parts.Find("Wheel_FR");
            _wheelRL = parts.Find("Wheel_RL");
            _wheelRR = parts.Find("Wheel_RR");
            _steeringWheel = parts.Find("SteeringWheel");
            if (_steeringWheel != null)
                _steeringBaseLocalRot = _steeringWheel.localRotation;
        }

        public void ResetVelocities()
        {
            CurrentLinearVelocity = 0f;
            CurrentAngularVelocity = 0f;
            CurrentSteerAngleDeg = 0f;
        }

        public void Teleport(Vector3 position, Quaternion rotation)
        {
            ResetVelocities();
            transform.SetPositionAndRotation(position, rotation);
            if (_rb != null)
            {
                _rb.position = position;
                _rb.rotation = rotation;
            }
        }

        public void ApplyVelocityCommand(float targetV, float targetW, float dt)
        {
            float accelRate = Mathf.Abs(targetV) < Mathf.Abs(CurrentLinearVelocity) || (targetV * CurrentLinearVelocity < 0f)
                ? maxLinearDecel
                : maxLinearAccel;

            CurrentLinearVelocity = Mathf.MoveTowards(CurrentLinearVelocity, targetV, accelRate * dt);
            CurrentAngularVelocity = Mathf.MoveTowards(CurrentAngularVelocity, targetW, maxAngularAccel * dt);

            Quaternion currRot = _rb.rotation;
            Vector3 currFwd = currRot * Vector3.forward;

            // Planlayıcı (Hybrid A* & DWA) arka aks merkezli çalıştığından dönüşü arka aks etrafında uygula (sıfır yanal kayma)
            Vector3 currRearAxlePos = _rb.position + currFwd * _rearAxleLocalZ;

            float yawDeltaDeg = -CurrentAngularVelocity * Mathf.Rad2Deg * dt;
            Quaternion nextRot = currRot * Quaternion.Euler(0f, yawDeltaDeg, 0f);
            Vector3 nextFwd = nextRot * Vector3.forward;

            Vector3 midFwd = ((currFwd + nextFwd) * 0.5f).normalized;
            Vector3 nextRearAxlePos = currRearAxlePos + midFwd * (CurrentLinearVelocity * dt);
            Vector3 nextCenterPos = nextRearAxlePos - nextFwd * _rearAxleLocalZ;

            _rb.MoveRotation(nextRot);
            _rb.MovePosition(nextCenterPos);

            UpdateVisualParts(dt);
        }

        private void UpdateVisualParts(float dt)
        {
            if (Mathf.Abs(CurrentLinearVelocity) > 0.15f)
            {
                float steerRad = Mathf.Atan((CurrentAngularVelocity * wheelbase) / CurrentLinearVelocity);
                // w > 0 sola dönüş -> Unity sol el koordinatında Y ekseninde negatif açı sola bakar
                float targetSteerDeg = Mathf.Clamp(-steerRad * Mathf.Rad2Deg, -40f, 40f);
                CurrentSteerAngleDeg = Mathf.MoveTowards(CurrentSteerAngleDeg, targetSteerDeg, 180f * dt);
            }
            else
            {
                CurrentSteerAngleDeg = Mathf.MoveTowards(CurrentSteerAngleDeg, 0f, 140f * dt);
            }

            if (!animateVisualParts) return;

            float safeRadius = Mathf.Max(0.1f, wheelRadius);
            _wheelSpinDeg = Mathf.Repeat(_wheelSpinDeg + (CurrentLinearVelocity * dt / safeRadius) * Mathf.Rad2Deg, 360f);

            Quaternion rearSpin = Quaternion.Euler(_wheelSpinDeg, 0f, 0f);
            Quaternion frontSteerAndSpin = Quaternion.Euler(0f, CurrentSteerAngleDeg, 0f) * rearSpin;

            if (_wheelFL != null) _wheelFL.localRotation = frontSteerAndSpin;
            if (_wheelFR != null) _wheelFR.localRotation = frontSteerAndSpin;
            if (_wheelRL != null) _wheelRL.localRotation = rearSpin;
            if (_wheelRR != null) _wheelRR.localRotation = rearSpin;
            if (_steeringWheel != null)
                _steeringWheel.localRotation = _steeringBaseLocalRot * Quaternion.Euler(0f, -CurrentSteerAngleDeg * 2.8f, 0f);
        }
    }
}

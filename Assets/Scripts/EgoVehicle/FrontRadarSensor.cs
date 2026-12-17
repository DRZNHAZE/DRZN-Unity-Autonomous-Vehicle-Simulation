using UnityEngine;

namespace DRZN
{
    public class FrontRadarSensor : BaseSensor
    {
        [Header("Ön Radar Parametreleri")]
        public float maxRange = 35f;
        public float beamRadius = 0.85f;

        public bool HasTarget { get; private set; }
        public float TargetDistance { get; private set; }
        public float RelativeClosingSpeed { get; private set; }
        public float TimeToCollision { get; private set; }

        private float _prevDistance;
        private bool _hadTargetLastFrame;

        public override void Scan(float dt)
        {
            if (Physics.SphereCast(transform.position, beamRadius, transform.forward, out RaycastHit hit, maxRange, detectionMask, QueryTriggerInteraction.Ignore))
            {
                HasTarget = true;
                TargetDistance = hit.distance;

                if (_hadTargetLastFrame && dt > 0.0001f)
                {
                    float rawClosing = (_prevDistance - TargetDistance) / dt;
                    RelativeClosingSpeed = Mathf.Lerp(RelativeClosingSpeed, rawClosing, 0.45f);
                }
                else
                {
                    RelativeClosingSpeed = 0f;
                }

                TimeToCollision = RelativeClosingSpeed > 0.1f ? TargetDistance / RelativeClosingSpeed : float.PositiveInfinity;
                _prevDistance = TargetDistance;
                _hadTargetLastFrame = true;
            }
            else
            {
                HasTarget = false;
                TargetDistance = maxRange;
                RelativeClosingSpeed = 0f;
                TimeToCollision = float.PositiveInfinity;
                _hadTargetLastFrame = false;
            }
        }

        private void OnDrawGizmos()
        {
            if (!drawGizmos) return;
            Gizmos.color = HasTarget ? Color.magenta : Color.cyan;
            Vector3 endPos = transform.position + transform.forward * (HasTarget ? TargetDistance : maxRange);
            Gizmos.DrawLine(transform.position, endPos);
            Gizmos.DrawWireSphere(endPos, beamRadius);
        }
    }
}
using UnityEngine;

namespace DRZN
{
    [DefaultExecutionOrder(-100)]
    public class DynamicObstacleAgent : MonoBehaviour
    {
        [Header("P2 Dinamik Engel Davranışı")]
        public DynamicBehaviorType behavior = DynamicBehaviorType.Crossing;
        public float moveSpeed = 2.4f;
        public float patrolDistance = 12f;
        public Vector3 moveAxis = Vector3.right;
        public int behaviorSeed = 7;

        private Vector3 _anchorPos;
        private Quaternion _anchorRot;
        private float _phaseTimer;
        private bool _suddenStopped;
        private float _stopCountdown;
        private Rigidbody _rb;

        private void Awake()
        {
            _anchorPos = transform.position;
            _anchorRot = transform.rotation;

            if (TryGetComponent(out _rb))
            {
                _rb.isKinematic = true;
                _rb.useGravity = false;
                _rb.interpolation = RigidbodyInterpolation.Interpolate;
            }

            ResetWithSeed(behaviorSeed);
        }

        public void ResetWithSeed(int seed)
        {
            behaviorSeed = seed;
            transform.SetPositionAndRotation(_anchorPos, _anchorRot);
            if (_rb != null)
            {
                _rb.position = _anchorPos;
                _rb.rotation = _anchorRot;
            }

            System.Random rng = new System.Random(seed + GetInstanceID());
            _phaseTimer = (float)rng.NextDouble() * Mathf.PI * 2f;
            _suddenStopped = false;
            _stopCountdown = 2.5f + (float)rng.NextDouble() * 3.0f;
        }

        private void FixedUpdate()
        {
            float dt = Time.fixedDeltaTime;
            Vector3 dir = moveAxis.sqrMagnitude > 0.001f ? moveAxis.normalized : transform.forward;

            if (behavior == DynamicBehaviorType.SuddenStop)
            {
                _stopCountdown -= dt;
                if (_stopCountdown <= 0f)
                {
                    _suddenStopped = !_suddenStopped;
                    _stopCountdown = _suddenStopped ? 2.2f : 3.5f;
                }
                if (_suddenStopped) return;
            }

            _phaseTimer += (moveSpeed / Mathf.Max(1f, patrolDistance)) * dt;
            float offset = Mathf.Sin(_phaseTimer) * (patrolDistance * 0.5f);
            Vector3 nextPos = _anchorPos + dir * offset;

            if (_rb != null)
                _rb.MovePosition(nextPos);
            else
                transform.position = nextPos;
        }
    }
}

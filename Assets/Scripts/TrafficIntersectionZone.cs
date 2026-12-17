using System.Collections.Generic;
using UnityEngine;

namespace DRZN
{
    public class TrafficIntersectionZone : MonoBehaviour
    {
        public static readonly List<TrafficIntersectionZone> All = new List<TrafficIntersectionZone>();

        public float radius = 7.5f;

        public Vector3 Center => transform.position;

        private void OnEnable()
        {
            if (!All.Contains(this))
                All.Add(this);
        }

        private void OnDisable()
        {
            All.Remove(this);
        }

        private void OnDrawGizmos()
        {
            Gizmos.color = new Color(1f, 0.85f, 0.15f, 0.7f);
            Gizmos.DrawWireSphere(transform.position, radius);
        }
    }
}

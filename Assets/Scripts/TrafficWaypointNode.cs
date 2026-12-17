using System.Collections.Generic;
using UnityEngine;

namespace DRZN
{
    public class TrafficWaypointNode : MonoBehaviour
    {
        [Tooltip("Bu düğümden sonra gidilebilecek sonraki şerit veya kavşak çıkış düğümleri")]
        public List<TrafficWaypointNode> nextNodes = new List<TrafficWaypointNode>();

        [Tooltip("Bu segmentteki maksimum hız limiti (m/s)")]
        public float segmentSpeedLimit = 8.5f;

        [Tooltip("Kavşak/yol verme noktası ise işaretlenebilir")]
        public bool isYieldPoint = false;

        public TrafficWaypointNode GetNextNode()
        {
            if (nextNodes == null || nextNodes.Count == 0)
                return null;

            int validCount = 0;
            for (int i = 0; i < nextNodes.Count; i++)
                if (nextNodes[i] != null) validCount++;

            if (validCount == 0) return null;

            int pick = Random.Range(0, validCount);
            for (int i = 0; i < nextNodes.Count; i++)
            {
                if (nextNodes[i] == null) continue;
                if (pick == 0) return nextNodes[i];
                pick--;
            }
            return null;
        }

        private void OnDrawGizmos()
        {
            Gizmos.color = isYieldPoint ? new Color(1f, 0.45f, 0.1f, 0.9f) : new Color(0.2f, 0.9f, 0.4f, 0.85f);
            Gizmos.DrawSphere(transform.position + Vector3.up * 0.2f, 0.45f);

            if (nextNodes == null) return;
            for (int i = 0; i < nextNodes.Count; i++)
            {
                if (nextNodes[i] == null) continue;
                Vector3 a = transform.position + Vector3.up * 0.2f;
                Vector3 b = nextNodes[i].transform.position + Vector3.up * 0.2f;
                Gizmos.DrawLine(a, b);

                Vector3 dir = (b - a).normalized;
                Vector3 mid = Vector3.Lerp(a, b, 0.65f);
                Vector3 right = Vector3.Cross(Vector3.up, dir) * 0.35f;
                Gizmos.DrawLine(mid, mid - dir * 0.6f + right);
                Gizmos.DrawLine(mid, mid - dir * 0.6f - right);
            }
        }
    }
}
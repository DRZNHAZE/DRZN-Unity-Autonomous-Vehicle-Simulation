using System.Collections.Generic;
using UnityEngine;

namespace DRZN
{
    [DefaultExecutionOrder(-50)]
    public class SingleStarter : MonoBehaviour
    {
        [Header("Sensör Zamanlayıcı")]
        public bool autoCollectSensors = true;
        public bool keepRunningInBackground = true;
        public List<BaseSensor> sensors = new List<BaseSensor>();

        private void Awake()
        {
            if (keepRunningInBackground)
                Application.runInBackground = true;

            if (autoCollectSensors)
                RefreshSensorList();
        }

        public void RefreshSensorList()
        {
            sensors.Clear();
            sensors.AddRange(FindObjectsByType<BaseSensor>(FindObjectsSortMode.None));
        }

        private void FixedUpdate()
        {
            // Kinematic Rigidbody hareketlerinden sonra fizik sahnesini tek seferde senkronize et
            Physics.SyncTransforms();

            float dt = Time.fixedDeltaTime;
            for (int i = 0; i < sensors.Count; i++)
            {
                if (sensors[i] != null)
                    sensors[i].TickSensor(dt);
            }
        }
    }
}

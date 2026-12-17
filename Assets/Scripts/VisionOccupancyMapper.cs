using UnityEngine;

namespace DRZN
{
    public class VisionOccupancyMapper : MonoBehaviour
    {
        [Header("P3 Görüntü Kaynağı ve Grid")]
        public Camera topDownCamera;
        public RenderTexture topDownRenderTexture;
        public Texture2D externalTestImage;
        public GridMapBuilder gridBuilder;

        [Header("Segmentasyon ve Morfoloji Ayarları")]
        [Range(0.05f, 0.60f)] public float wallChromaThreshold = 0.14f;
        [Range(0.01f, 0.50f)] public float darkShadowThreshold = 0.03f;
        [Range(0.25f, 0.90f)] public float brightRoofThreshold = 0.36f;
        public bool applyMorphologicalFilter = true;
        public bool syncToPlanningGrid = false;

        [Header("P3 Duyarlılık / Gürültü Testi")]
        [Range(0f, 0.4f)] public float syntheticGaussianNoise = 0f;
        [Range(-0.3f, 0.3f)] public float syntheticBrightnessBias = 0f;

        public Texture2D SegmentationOverlayTexture { get; private set; }
        public float LastComputedIoU { get; private set; } = 1f;

        private Texture2D _readbackTex;
        private Color32[] _overlayPixels;
        private byte[] _visionRawCells;
        private byte[] _morphTemp;
        private byte[] _groundTruthBackup;

        private Vector3 _camCapturePos;
        private Quaternion _camCaptureRot;
        private float _camCaptureOrthoSize;
        private bool _hasCapturedCamPose;

        private void Awake()
        {
            CaptureTopDownCameraPoseIfNeeded();
        }

        private void CaptureTopDownCameraPoseIfNeeded()
        {
            if (!_hasCapturedCamPose && topDownCamera != null)
            {
                _camCapturePos = topDownCamera.transform.position;
                _camCaptureRot = topDownCamera.transform.rotation;
                _camCaptureOrthoSize = topDownCamera.orthographicSize;
                _hasCapturedCamPose = true;
            }
        }

        private void OnDestroy()
        {
            if (_readbackTex != null) Destroy(_readbackTex);
            if (SegmentationOverlayTexture != null) Destroy(SegmentationOverlayTexture);
        }

        public void CaptureGroundTruthFromPhysics()
        {
            if (gridBuilder == null || gridBuilder.CellStates == null) return;
            _groundTruthBackup = new byte[gridBuilder.CellStates.Length];
            for (int i = 0; i < gridBuilder.CellStates.Length; i++)
                _groundTruthBackup[i] = gridBuilder.CellStates[i] == 1 ? (byte)1 : (byte)0;
        }

        public void RestorePhysicsGroundTruth()
        {
            if (gridBuilder == null || _groundTruthBackup == null) return;
            gridBuilder.ApplyVisionRawMask(_groundTruthBackup, gridBuilder.Width, gridBuilder.Height);
        }

        public float ProcessTopDownVision(int noiseSeed = 101)
        {
            if (gridBuilder == null || gridBuilder.CellStates == null) return 0f;
            if (_groundTruthBackup == null || _groundTruthBackup.Length != gridBuilder.CellStates.Length)
                CaptureGroundTruthFromPhysics();

            CaptureTopDownCameraPoseIfNeeded();

            bool restoreCam = _hasCapturedCamPose && topDownCamera != null;
            Vector3 savedPos = restoreCam ? topDownCamera.transform.position : Vector3.zero;
            Quaternion savedRot = restoreCam ? topDownCamera.transform.rotation : Quaternion.identity;
            float savedOrtho = restoreCam ? topDownCamera.orthographicSize : 0f;

            try
            {
                if (restoreCam)
                {
                    topDownCamera.transform.SetPositionAndRotation(_camCapturePos, _camCaptureRot);
                    topDownCamera.orthographicSize = _camCaptureOrthoSize;
                }

                return ProcessTopDownVisionInternal(noiseSeed);
            }
            finally
            {
                if (restoreCam)
                {
                    topDownCamera.transform.SetPositionAndRotation(savedPos, savedRot);
                    topDownCamera.orthographicSize = savedOrtho;
                }
            }
        }

        private float ProcessTopDownVisionInternal(int noiseSeed)
        {

            Texture2D src = AcquireSourceTexture();
            if (src == null) return 0f;

            int imgW = src.width;
            int imgH = src.height;
            Color32[] srcPixels = src.GetPixels32();

            int gW = gridBuilder.Width;
            int gH = gridBuilder.Height;
            int totalCells = gW * gH;

            if (_visionRawCells == null || _visionRawCells.Length != totalCells)
            {
                _visionRawCells = new byte[totalCells];
                _morphTemp = new byte[totalCells];
            }

            if (SegmentationOverlayTexture == null || SegmentationOverlayTexture.width != imgW || SegmentationOverlayTexture.height != imgH)
            {
                SegmentationOverlayTexture = new Texture2D(imgW, imgH, TextureFormat.RGBA32, false);
                _overlayPixels = new Color32[imgW * imgH];
            }

            System.Random rng = new System.Random(noiseSeed);

            float effectiveChromaThresh = Mathf.Min(0.11f, wallChromaThreshold);
            float effectiveDarkThresh = Mathf.Min(0.03f, darkShadowThreshold);

            for (int i = 0; i < srcPixels.Length; i++)
            {
                Color32 c = srcPixels[i];
                float r = c.r * (1f / 255f);
                float g = c.g * (1f / 255f);
                float b = c.b * (1f / 255f);

                float maxC = r > g ? (r > b ? r : b) : (g > b ? g : b);
                float minC = r < g ? (r < b ? r : b) : (g < b ? g : b);
                float chroma = maxC - minC;
                float lum = 0.299f * r + 0.587f * g + 0.114f * b;

                if (syntheticGaussianNoise > 0f)
                {
                    float n = ((float)rng.NextDouble() * 2f - 1f) * syntheticGaussianNoise;
                    chroma += Mathf.Abs(n) * 0.35f;
                    lum += n * 0.5f;
                }
                lum += syntheticBrightnessBias;

                // Asfalt yol düşük doygunluklu koyu-orta nötr gridir; çim/ağaç yüksek doygunluklu, kaldırım ve çatılar parlaktır
                bool isObstaclePixel = (chroma > effectiveChromaThresh) ||
                                       (lum > brightRoofThreshold) ||
                                       (lum < effectiveDarkThresh);
                _overlayPixels[i] = isObstaclePixel
                    ? new Color32(235, 64, 52, 220)
                    : new Color32(46, 204, 113, 120);
            }

            SegmentationOverlayTexture.SetPixels32(_overlayPixels);
            SegmentationOverlayTexture.Apply(false);

            // Kameranın gerçek 3B projeksiyon matrisini (rotasyon dahil, ör. Y=270°) doğrudan kullanarak UV eşlemesi yap
            bool hasCamera = topDownCamera != null;
            Matrix4x4 vpMatrix = hasCamera
                ? topDownCamera.projectionMatrix * topDownCamera.worldToCameraMatrix
                : Matrix4x4.identity;

            Bounds fallbackBounds = new Bounds(Vector3.zero, new Vector3(180f, 10f, 180f));
            float groundY = gridBuilder.groundElevation;

            int intersection = 0;
            int union = 0;
            bool[] inViewMask = new bool[totalCells];

            for (int gx = 0; gx < gW; gx++)
            {
                int col = gx * gH;
                float wx = gridBuilder.worldOrigin.x + (gx + 0.5f) * gridBuilder.cellSize;

                for (int gy = 0; gy < gH; gy++)
                {
                    float wz = gridBuilder.worldOrigin.y + (gy + 0.5f) * gridBuilder.cellSize;
                    float u, v;

                    if (hasCamera)
                    {
                        float clipX = vpMatrix.m00 * wx + vpMatrix.m01 * groundY + vpMatrix.m02 * wz + vpMatrix.m03;
                        float clipY = vpMatrix.m10 * wx + vpMatrix.m11 * groundY + vpMatrix.m12 * wz + vpMatrix.m13;
                        float clipW = vpMatrix.m30 * wx + vpMatrix.m31 * groundY + vpMatrix.m32 * wz + vpMatrix.m33;
                        if (Mathf.Abs(clipW) < 0.0001f) clipW = 1f;
                        u = (clipX / clipW) * 0.5f + 0.5f;
                        v = (clipY / clipW) * 0.5f + 0.5f;
                    }
                    else
                    {
                        u = Mathf.InverseLerp(fallbackBounds.min.x, fallbackBounds.max.x, wx);
                        v = Mathf.InverseLerp(fallbackBounds.min.z, fallbackBounds.max.z, wz);
                    }

                    int idx = col + gy;
                    if (u < 0f || u > 1f || v < 0f || v > 1f)
                    {
                        _visionRawCells[idx] = _groundTruthBackup[idx];
                        inViewMask[idx] = false;
                        continue;
                    }

                    inViewMask[idx] = true;
                    int px = Mathf.Clamp(Mathf.RoundToInt(u * (imgW - 1)), 0, imgW - 1);
                    int py = Mathf.Clamp(Mathf.RoundToInt(v * (imgH - 1)), 0, imgH - 1);
                    Color32 maskCol = _overlayPixels[py * imgW + px];
                    _visionRawCells[idx] = maskCol.r > 150 ? (byte)1 : (byte)0;
                }
            }

            if (applyMorphologicalFilter)
                Apply3x3MajorityClosing(gW, gH);

            for (int i = 0; i < totalCells; i++)
            {
                if (!inViewMask[i]) continue;
                bool gtObs = _groundTruthBackup[i] == 1;
                bool predObs = _visionRawCells[i] == 1;
                if (gtObs && predObs) intersection++;
                if (gtObs || predObs) union++;
            }

            if (syncToPlanningGrid)
                gridBuilder.ApplyVisionRawMask(_visionRawCells, gW, gH);

            LastComputedIoU = union > 0 ? (float)intersection / union : 1f;
            return LastComputedIoU;
        }

        private void Apply3x3MajorityClosing(int w, int h)
        {
            // 1. Geçiş: İnce beyaz şerit/yaya geçidi çizgilerini yola katmak için erozyon ağırlıklı filtre (>= 6 komşu)
            System.Array.Copy(_visionRawCells, _morphTemp, _visionRawCells.Length);
            for (int x = 1; x < w - 1; x++)
            {
                int col = x * h;
                for (int y = 1; y < h - 1; y++)
                {
                    int neighbors =
                        _morphTemp[(x - 1) * h + (y - 1)] + _morphTemp[(x - 1) * h + y] + _morphTemp[(x - 1) * h + (y + 1)] +
                        _morphTemp[x * h + (y - 1)]       + _morphTemp[x * h + y]       + _morphTemp[x * h + (y + 1)] +
                        _morphTemp[(x + 1) * h + (y - 1)] + _morphTemp[(x + 1) * h + y] + _morphTemp[(x + 1) * h + (y + 1)];

                    _visionRawCells[col + y] = neighbors >= 6 ? (byte)1 : (byte)0;
                }
            }

            // 2. Geçiş: Gürültü boşluklarını kapatan 3x3 çoğunluk kapanışı (>= 5 komşu)
            System.Array.Copy(_visionRawCells, _morphTemp, _visionRawCells.Length);
            for (int x = 1; x < w - 1; x++)
            {
                int col = x * h;
                for (int y = 1; y < h - 1; y++)
                {
                    int neighbors =
                        _morphTemp[(x - 1) * h + (y - 1)] + _morphTemp[(x - 1) * h + y] + _morphTemp[(x - 1) * h + (y + 1)] +
                        _morphTemp[x * h + (y - 1)]       + _morphTemp[x * h + y]       + _morphTemp[x * h + (y + 1)] +
                        _morphTemp[(x + 1) * h + (y - 1)] + _morphTemp[(x + 1) * h + y] + _morphTemp[(x + 1) * h + (y + 1)];

                    _visionRawCells[col + y] = neighbors >= 5 ? (byte)1 : (byte)0;
                }
            }
        }

        private Texture2D AcquireSourceTexture()
        {
            if (externalTestImage != null) return externalTestImage;

            if (topDownCamera != null && topDownRenderTexture != null)
            {
                topDownCamera.Render();
                if (_readbackTex == null || _readbackTex.width != topDownRenderTexture.width || _readbackTex.height != topDownRenderTexture.height)
                    _readbackTex = new Texture2D(topDownRenderTexture.width, topDownRenderTexture.height, TextureFormat.RGB24, false);

                RenderTexture prev = RenderTexture.active;
                RenderTexture.active = topDownRenderTexture;
                _readbackTex.ReadPixels(new Rect(0, 0, topDownRenderTexture.width, topDownRenderTexture.height), 0, 0);
                _readbackTex.Apply(false);
                RenderTexture.active = prev;
                return _readbackTex;
            }
            return null;
        }
    }
}

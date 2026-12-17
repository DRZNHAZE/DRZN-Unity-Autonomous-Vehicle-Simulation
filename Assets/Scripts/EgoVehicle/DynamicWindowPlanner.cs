using System.Collections.Generic;
using UnityEngine;

namespace DRZN
{
    public class DynamicWindowPlanner
    {
        public float cruiseSpeed = 8.33f;
        public float maxSpeed = 16.67f;
        public float maxReverseSpeed = 2.8f;
        public float wheelbase = 3.1f;
        public float maxSteeringAngleDeg = 44f;
        public float maxAccel = 11.0f;
        public float maxBrake = 15.0f;
        public float bodyRadius = 1.05f;

        public float rearCircleOffset = -0.35f;
        public float midCircleOffset = 1.65f;
        public float frontCircleOffset = 3.55f;
        public float simDt = 0.11f;

        public float headingWeight = 2.6f;
        public float pathTrackWeight = 2.2f;
        public float clearanceWeight = 1.6f;
        public float velocityWeight = 4.2f;
        public float steerSmoothWeight = 0.55f;

        [Header("Adaptif Takip (ACC) ve Sollama Ayarları")]
        public float safeFollowDistance = 6.2f;
        public float accDetectionRange = 20.0f;
        public float overtakeTriggerDistance = 10.5f;
        public float overtakeLaneOffset = 3.15f;
        public float minOvertakeSpeedAdvantage = 1.6f;

        private static readonly float[] SteerFractions =
        {
            -1.00f, -0.82f, -0.65f, -0.48f, -0.32f, -0.18f, -0.09f, -0.04f, -0.015f, -0.005f,
            0.00f,
            0.005f, 0.015f, 0.04f, 0.09f, 0.18f, 0.32f, 0.48f, 0.65f, 0.82f, 1.00f
        };

        private static readonly float[] ReverseSteerFractions =
        {
            -1.00f, -0.80f, -0.60f, -0.40f, -0.20f, 0.00f, 0.20f, 0.40f, 0.60f, 0.80f, 1.00f
        };

        private readonly List<Vector2> _filteredStatic = new List<Vector2>(160);
        private float _arcManeuverTimer;
        private float _arcManeuverV;
        private float _arcManeuverW;

        private float _reverseEscapeTimer;
        private float _reverseEscapeV;
        private float _reverseEscapeW;
        private float _postEscapeTimer;

        private bool _isOvertaking;
        private float _overtakeHoldTimer;
        private float _activeOvertakeOffset = 3.15f;
        private float _zeroSpeedStuckTimer;
        private float _smoothedCornerCap = 8.33f;

        public bool IsRecovering => _arcManeuverTimer > 0f || _reverseEscapeTimer > 0f;
        public bool IsOvertaking => _isOvertaking;
        public bool IsWaitingForTraffic { get; private set; }

        public void ResetState()
        {
            _arcManeuverTimer = 0f;
            _arcManeuverV = 0f;
            _arcManeuverW = 0f;
            _reverseEscapeTimer = 0f;
            _reverseEscapeV = 0f;
            _reverseEscapeW = 0f;
            _postEscapeTimer = 0f;
            _isOvertaking = false;
            _overtakeHoldTimer = 0f;
            _activeOvertakeOffset = overtakeLaneOffset;
            _zeroSpeedStuckTimer = 0f;
            _smoothedCornerCap = cruiseSpeed;
            IsWaitingForTraffic = false;
        }

        public bool TriggerShortReverseEscape(PerceptionSnapshot state, float turnSign)
        {
            if (_reverseEscapeTimer > 0f) return true;

            FilterStaticObstacles(state.position2D, state.staticObstaclePoints2D, 0.90f);

            float maxSteerRad = maxSteeringAngleDeg * Mathf.Deg2Rad;
            float backSpeed = -1.8f;
            float preferredSteer = -turnSign * 0.85f;

            float[] candidateFractions = { preferredSteer, 0.0f, -preferredSteer, 0.95f, -0.95f };
            float bestClearance = -1f;
            float chosenW = 0f;
            bool foundRearSpace = false;

            for (int i = 0; i < candidateFractions.Length; i++)
            {
                float steerRad = candidateFractions[i] * maxSteerRad;
                float wCandidate = (backSpeed / wheelbase) * Mathf.Tan(steerRad);

                EvaluateTrajectoryDynamic(state.position2D, state.headingRad, backSpeed, wCandidate, 0.85f, 0.85f,
                    _filteredStatic, state.dynamicObstacles, null, true,
                    out _, out float rearClearance, out _, out float impactDist, out _);

                if (rearClearance > 0.14f && impactDist > 0.90f && rearClearance > bestClearance)
                {
                    bestClearance = rearClearance;
                    chosenW = wCandidate;
                    foundRearSpace = true;
                }
            }

            if (!foundRearSpace) return false;

            _arcManeuverTimer = 0f;
            _reverseEscapeTimer = 1.2f;
            _reverseEscapeV = backSpeed;
            _reverseEscapeW = chosenW;
            _postEscapeTimer = 1.0f;
            _zeroSpeedStuckTimer = 0f;
            return true;
        }

        public VelocityCommand ComputeControl(
            PerceptionSnapshot state,
            Vector2 localLookaheadTarget,
            Vector2 nearestPathPoint,
            float finalGoalDist,
            float upcomingIntegratedTurnDeg = 0f,
            float approachSpeedCap = 14.5f,
            bool isReverseSegment = false,
            float prevAngularW = 0f,
            float desiredSegmentHeadingRad = float.NaN,
            float rearMinDist = float.PositiveInfinity,
            bool rearLeftBlocked = false,
            bool rearCenterBlocked = false,
            bool rearRightBlocked = false,
            IReadOnlyList<TrackedVehicleInfo> trackedVehicles = null,
            bool forbidOvertake = false)
        {
            float dt = Time.fixedDeltaTime > 0f ? Time.fixedDeltaTime : 0.02f;
            IsWaitingForTraffic = false;

            if (_reverseEscapeTimer > 0f)
            {
                if (rearCenterBlocked || rearMinDist < 0.55f)
                {
                    _reverseEscapeTimer = 0f;
                    return new VelocityCommand
                    {
                        linearV = 0f,
                        angularW = 0f,
                        emergencyStop = true,
                        missionState = MissionState.ReverseEscape,
                        stateReason = $"ARKA PARK SENSÖRÜ DURDU ({rearMinDist:F2}m)"
                    };
                }

                FilterStaticObstacles(state.position2D, state.staticObstaclePoints2D, 0.65f);
                EvaluateTrajectoryDynamic(state.position2D, state.headingRad, _reverseEscapeV, _reverseEscapeW, 0.55f, 0.55f,
                    _filteredStatic, state.dynamicObstacles, trackedVehicles, true,
                    out _, out float rearClearance, out _, out float rearImpactDist, out _);

                if (rearClearance <= 0.08f || rearImpactDist < 0.55f)
                {
                    _reverseEscapeTimer = 0f;
                    return new VelocityCommand
                    {
                        linearV = 0f,
                        angularW = 0f,
                        emergencyStop = true,
                        missionState = MissionState.ReverseEscape,
                        stateReason = "ARKA SENSÖR — GERİ ENGEL DURDU"
                    };
                }

                _reverseEscapeTimer -= dt;
                return new VelocityCommand
                {
                    linearV = _reverseEscapeV,
                    angularW = _reverseEscapeW,
                    emergencyStop = false,
                    missionState = MissionState.ReverseEscape,
                    stateReason = "GERİ VİTES KURTARMA"
                };
            }

            if (_postEscapeTimer > 0f)
                _postEscapeTimer = Mathf.Max(0f, _postEscapeTimer - dt);

            if (finalGoalDist < 1.2f)
            {
                ResetState();
                return new VelocityCommand
                {
                    linearV = 0f,
                    angularW = 0f,
                    emergencyStop = false,
                    missionState = MissionState.GoalReached,
                    stateReason = "HEDEFE ULAŞILDI"
                };
            }

            if (isReverseSegment)
                return ComputeReverseControl(
                    state, localLookaheadTarget, nearestPathPoint, approachSpeedCap, desiredSegmentHeadingRad, prevAngularW,
                    rearMinDist, rearLeftBlocked, rearCenterBlocked, rearRightBlocked, trackedVehicles);

            if ((state.frontTTC < 0.25f && state.currentSpeed > 6.0f) || state.forwardObstacleDist < 0.35f)
            {
                _isOvertaking = false;
                _overtakeHoldTimer = 0f;

                if (trackedVehicles != null)
                {
                    Vector2 fwdCheck = new Vector2(Mathf.Cos(state.headingRad), Mathf.Sin(state.headingRad));
                    for (int i = 0; i < trackedVehicles.Count; i++)
                    {
                        Vector2 rel = trackedVehicles[i].position - state.position2D;
                        if (rel.sqrMagnitude < 81f && Vector2.Dot(rel, fwdCheck) > -0.5f)
                        {
                            IsWaitingForTraffic = true;
                            break;
                        }
                    }
                }

                return new VelocityCommand
                {
                    linearV = 0f,
                    angularW = Mathf.MoveTowards(prevAngularW, 0f, 3.0f * dt),
                    emergencyStop = true,
                    missionState = MissionState.DynamicAvoidance,
                    stateReason = $"ACİL FREN (Ön: {state.forwardObstacleDist:F1}m)"
                };
            }

            Vector2 fwd = new Vector2(Mathf.Cos(state.headingRad), Mathf.Sin(state.headingRad));
            Vector2 egoLeft = new Vector2(-fwd.y, fwd.x);
            Vector2 pathDir = localLookaheadTarget - nearestPathPoint;
            if (pathDir.sqrMagnitude < 0.04f)
                pathDir = localLookaheadTarget - state.position2D;
            Vector2 roadFwd = pathDir.sqrMagnitude > 0.001f ? pathDir.normalized : fwd;
            Vector2 roadLeft = new Vector2(-roadFwd.y, roadFwd.x);

            bool hasPedestrianNearby = false;
            if (state.dynamicObstacles != null)
            {
                for (int i = 0; i < state.dynamicObstacles.Count; i++)
                {
                    if ((state.dynamicObstacles[i].position - state.position2D).sqrMagnitude <= 144f)
                    {
                        hasPedestrianNearby = true;
                        break;
                    }
                }
            }

            // Ön Radar (lineer/ön koridor ışını): yalnızca aracın ön doğrultusundaki aracın takip mesafesini ölçer
            bool radarHasLeadVehicle = false;
            float radarLeadGap = float.PositiveInfinity;
            float radarLeadSpeed = maxSpeed;
            float radarLeadHalfLength = 2.0f;
            float radarLeadHeadingDiffDeg = 0f;
            float leadLateralFromRoad = 0f;
            bool hasCrossTrafficAhead = false;
            float minCrossConflictLongitudinal = float.PositiveInfinity;

            if (trackedVehicles != null)
            {
                for (int i = 0; i < trackedVehicles.Count; i++)
                {
                    TrackedVehicleInfo car = trackedVehicles[i];
                    Vector2 rel = car.position - state.position2D;
                    float longitudinal = Vector2.Dot(rel, roadFwd);
                    float lateral = Vector2.Dot(rel, roadLeft);
                    float headingDiff = Mathf.Abs(Mathf.DeltaAngle(state.headingRad * Mathf.Rad2Deg, car.headingRad * Mathf.Rad2Deg));

                    if (headingDiff > 45f && headingDiff < 135f)
                    {
                        bool inForwardCorridor = longitudinal > 0.5f && longitudinal < 20.0f && Mathf.Abs(lateral) < 4.5f;
                        float lateralApproachSpeed = Vector2.Dot(car.velocity, -Mathf.Sign(lateral) * roadLeft);
                        bool approachingCorridor = longitudinal > 1.5f && longitudinal < 26.0f && Mathf.Abs(lateral) < 14.0f &&
                                                   Vector2.Dot(car.velocity, -rel.normalized) > 0.25f &&
                                                   (Mathf.Abs(lateral) / Mathf.Max(0.5f, lateralApproachSpeed) < 3.5f);

                        if (inForwardCorridor || approachingCorridor)
                        {
                            hasCrossTrafficAhead = true;
                            if (longitudinal < minCrossConflictLongitudinal)
                                minCrossConflictLongitudinal = longitudinal;
                        }
                    }

                    // Ön radar ışını: aracın baktığı doğrultuda (fwd) dar koridor içindeki öndeki araç
                    float fwdDist = Vector2.Dot(rel, fwd);
                    float latFromEgoRadar = Mathf.Abs(Vector2.Dot(rel, egoLeft));
                    float roadLatOfCar = Vector2.Dot(car.position - nearestPathPoint, roadLeft);

                    if (fwdDist > 0.5f && fwdDist < accDetectionRange && latFromEgoRadar < 1.25f && headingDiff < 45f)
                    {
                        float alongVel = Vector2.Dot(car.velocity, fwd);
                        if (alongVel > -1.5f)
                        {
                            float bumperGap = Mathf.Max(0f, fwdDist - frontCircleOffset - car.halfLength);
                            if (bumperGap < radarLeadGap)
                            {
                                radarHasLeadVehicle = true;
                                radarLeadGap = bumperGap;
                                radarLeadSpeed = Mathf.Max(0f, alongVel);
                                radarLeadHalfLength = Mathf.Max(1.5f, car.halfLength);
                                radarLeadHeadingDiffDeg = headingDiff;
                                leadLateralFromRoad = roadLatOfCar;
                            }
                        }
                    }
                }
            }

            float currentForwardSpeed = Mathf.Max(0f, state.currentSpeed);
            float desiredCruiseSpeed = Mathf.Min(cruiseSpeed, approachSpeedCap);
            float speedAdvantage = Mathf.Max(currentForwardSpeed, desiredCruiseSpeed) - radarLeadSpeed;

            // LiDAR statik nokta filtresi: sollama sırasında da kenar/statik engel ve yay boşluğu için aktif
            float staticPredictTime = Mathf.Clamp(0.45f + currentForwardSpeed * 0.022f, 0.45f, 0.78f);
            FilterStaticObstacles(state.position2D, state.staticObstaclePoints2D, staticPredictTime);

            bool leftLaneClear = TryComputeSafeOvertakeOffset(
                nearestPathPoint, state.position2D, roadFwd, roadLeft, _filteredStatic, trackedVehicles,
                leadLateralFromRoad, out float computedOvertakeOffset);

            bool isSafeStraightForOvertake = !forbidOvertake &&
                                             !hasCrossTrafficAhead &&
                                             (approachSpeedCap >= cruiseSpeed - 1.0f) &&
                                             (upcomingIntegratedTurnDeg < 14.0f) &&
                                             (radarLeadHeadingDiffDeg < 14.0f);

            // Hız farkına göre sollama başlangıç mesafesi ve hedefi geçmeme kontrolü
            float dynamicOvertakeRange = overtakeTriggerDistance + Mathf.Max(0f, speedAdvantage) * 2.4f;
            float estPassDistance = Mathf.Max(14.0f, radarLeadGap + radarLeadHalfLength * 2.0f + 9.5f);
            bool enoughRoomBeforeGoal = finalGoalDist > estPassDistance + 6.0f;

            if (!_isOvertaking)
            {
                if (radarHasLeadVehicle && !hasPedestrianNearby && isSafeStraightForOvertake && leftLaneClear &&
                    enoughRoomBeforeGoal && radarLeadGap <= dynamicOvertakeRange && radarLeadGap >= 4.2f &&
                    speedAdvantage >= minOvertakeSpeedAdvantage)
                {
                    _isOvertaking = true;
                    _activeOvertakeOffset = computedOvertakeOffset;
                    _overtakeHoldTimer = 0.90f;
                }
            }
            else
            {
                if (leftLaneClear)
                    _activeOvertakeOffset = Mathf.Lerp(_activeOvertakeOffset, computedOvertakeOffset, 0.42f);

                bool alongsideOrClearing = IsPassingOrClearingVehicle(state, roadFwd, roadLeft, trackedVehicles);
                bool goalTooCloseToContinue = finalGoalDist < 6.0f;

                if (alongsideOrClearing && !hasCrossTrafficAhead && !goalTooCloseToContinue && !forbidOvertake)
                {
                    _overtakeHoldTimer = 0.25f;
                }
                else
                {
                    bool shouldAbortOrFinish = (!radarHasLeadVehicle && !alongsideOrClearing) ||
                                               hasCrossTrafficAhead ||
                                               goalTooCloseToContinue ||
                                               (!leftLaneClear && !alongsideOrClearing) ||
                                               (forbidOvertake && !alongsideOrClearing) ||
                                               (radarLeadGap > 2.5f && !isSafeStraightForOvertake && !alongsideOrClearing);
                    if (shouldAbortOrFinish)
                    {
                        _isOvertaking = false;
                        _overtakeHoldTimer = 0f;
                    }
                    else
                    {
                        _overtakeHoldTimer -= dt;
                        if (_overtakeHoldTimer <= 0f)
                        {
                            _isOvertaking = false;
                            _overtakeHoldTimer = 0f;
                        }
                    }
                }
            }

            // Sollama aktifken ön radar koridorunda araç yoksa ACC takip kısıtını devre dışı bırak
            bool hasLeadVehicle = radarHasLeadVehicle && (!_isOvertaking || radarLeadGap < safeFollowDistance * 0.80f);
            float leadGap = radarLeadGap;
            float leadSpeed = radarLeadSpeed;

            // Sollamaya başlarken daha net açıyla şerit dışına çıkmak için biraz daha yakın/keskin hedef noktası
            float overtakeLookaheadDist = (leadGap > 6.5f) ? 10.5f : 12.5f;
            Vector2 activeLookahead = _isOvertaking
                ? nearestPathPoint + roadFwd * overtakeLookaheadDist + roadLeft * _activeOvertakeOffset
                : localLookaheadTarget;

            Vector2 activePathPoint = _isOvertaking
                ? nearestPathPoint + roadLeft * _activeOvertakeOffset
                : nearestPathPoint;

            Vector2 toTarget = activeLookahead - state.position2D;
            float targetAngle = Mathf.Atan2(toTarget.y, toTarget.x);
            float signedAngleDiffDeg = Mathf.DeltaAngle(state.headingRad * Mathf.Rad2Deg, targetAngle * Mathf.Rad2Deg);
            float absAngleDiffDeg = Mathf.Abs(signedAngleDiffDeg);
            float turnSign = signedAngleDiffDeg >= 0f ? 1f : -1f;

            // Ultrasonik / dinamik engel ve araç yörünge tahmini: sollama sırasında da çarpışma ve yay açıklığı için aktif
            bool hasDynamicNearby = radarHasLeadVehicle || hasPedestrianNearby || _isOvertaking || hasCrossTrafficAhead;
            float dynamicPredictTime = hasDynamicNearby ? 1.55f : staticPredictTime;

            if (_arcManeuverTimer > 0f)
            {
                EvaluateTrajectoryDynamic(state.position2D, state.headingRad, _arcManeuverV, _arcManeuverW, staticPredictTime, dynamicPredictTime,
                    _filteredStatic, state.dynamicObstacles, trackedVehicles, false,
                    out _, out float arcClearance, out _, out _, out _);

                if (arcClearance > 0.06f)
                {
                    _arcManeuverTimer -= dt;
                    _zeroSpeedStuckTimer = 0f;
                    return new VelocityCommand
                    {
                        linearV = _arcManeuverV,
                        angularW = _arcManeuverW,
                        emergencyStop = false,
                        missionState = MissionState.ArcFlank,
                        stateReason = "ENGEL ETRAFINDA YAY MANEVRASI"
                    };
                }
                _arcManeuverTimer = 0f;
            }

            float activeMaxSpeed = _isOvertaking ? maxSpeed : Mathf.Min(cruiseSpeed, maxSpeed);
            float effectiveSharpness = Mathf.Max(absAngleDiffDeg, upcomingIntegratedTurnDeg);
            float targetCornerCap = activeMaxSpeed;
            if (effectiveSharpness > 35f)
            {
                float tTurn = Mathf.Clamp01((effectiveSharpness - 35f) / 85f);
                targetCornerCap = Mathf.Min(activeMaxSpeed, Mathf.Lerp(7.2f, 4.2f, tTurn));
            }
            else if (absAngleDiffDeg > 20f)
            {
                targetCornerCap = Mathf.Min(activeMaxSpeed, 7.6f);
            }

            float cornerRate = targetCornerCap < _smoothedCornerCap ? 3.5f : 2.8f;
            _smoothedCornerCap = Mathf.MoveTowards(_smoothedCornerCap, targetCornerCap, cornerRate * dt);
            float closingSpeed = hasLeadVehicle ? Mathf.Max(0f, currentForwardSpeed - leadSpeed) : 0f;
            float effectiveFollowDist = safeFollowDistance + currentForwardSpeed * 0.22f;
            float brakingMargin = (closingSpeed * closingSpeed) / (2f * Mathf.Max(6.0f, maxBrake * 0.75f)) + effectiveFollowDist;
            bool approachingTailgateOrBrakeLimit = hasLeadVehicle && leadGap <= brakingMargin;

            float smoothBrakeLimit = approachingTailgateOrBrakeLimit ? maxBrake : Mathf.Min(maxBrake, 9.5f);
            float minV = Mathf.Max(0f, currentForwardSpeed - smoothBrakeLimit * dt);
            float maxV = Mathf.Min(activeMaxSpeed, Mathf.Max(2.8f, currentForwardSpeed + maxAccel * dt));
            maxV = Mathf.Min(maxV, Mathf.Max(1.4f, approachSpeedCap));
            maxV = Mathf.Min(maxV, _smoothedCornerCap);

            if (hasLeadVehicle && !_isOvertaking && approachingTailgateOrBrakeLimit)
            {
                if (leadGap <= effectiveFollowDist)
                {
                    float gapDeficit = Mathf.Max(0f, effectiveFollowDist - leadGap);
                    float matchSpeed = Mathf.Max(0f, leadSpeed - gapDeficit * 0.85f);
                    maxV = Mathf.Min(maxV, matchSpeed);
                    minV = Mathf.Min(minV, maxV);
                }
                else
                {
                    float usableBrakeDist = Mathf.Max(0.25f, leadGap - effectiveFollowDist);
                    float safeApproachV = Mathf.Sqrt(leadSpeed * leadSpeed + 2f * 3.8f * usableBrakeDist);
                    maxV = Mathf.Min(maxV, safeApproachV);
                    minV = Mathf.Min(minV, maxV);
                }
            }

            if (hasLeadVehicle && !_isOvertaking && leadGap < effectiveFollowDist + 1.5f && currentForwardSpeed < 1.2f)
                IsWaitingForTraffic = true;

            if (hasCrossTrafficAhead && minCrossConflictLongitudinal < 24.0f)
            {
                float crossGap = minCrossConflictLongitudinal - frontCircleOffset - 3.2f;
                if (crossGap <= 0.5f)
                {
                    maxV = 0f;
                    minV = 0f;
                    IsWaitingForTraffic = true;
                }
                else
                {
                    float crossCap = Mathf.Sqrt(2f * 4.5f * crossGap);
                    maxV = Mathf.Min(maxV, crossCap);
                    minV = Mathf.Min(minV, maxV);
                    if (crossCap < 4.0f)
                        IsWaitingForTraffic = true;
                }

                if (maxV < 0.25f)
                {
                    _isOvertaking = false;
                    _overtakeHoldTimer = 0f;
                    _zeroSpeedStuckTimer = 0f;
                    return new VelocityCommand
                    {
                        linearV = 0f,
                        angularW = Mathf.MoveTowards(prevAngularW, 0f, 3.0f * dt),
                        emergencyStop = false,
                        missionState = MissionState.DynamicAvoidance,
                        stateReason = $"KAVŞAK ÇAPRAZ TRAFİK BEKLENİYOR ({Mathf.Max(0f, crossGap):F1}m)"
                    };
                }
            }

            if (finalGoalDist < 14.0f)
                maxV = Mathf.Min(maxV, Mathf.Max(2.2f, finalGoalDist * 1.0f));

            if (hasPedestrianNearby)
                maxV = Mathf.Min(maxV, 6.2f);

            if (minV > maxV) minV = maxV;

            bool isTightUTurn = effectiveSharpness > 75f && !_isOvertaking;
            float activeMaxSteerDeg = isTightUTurn ? Mathf.Max(maxSteeringAngleDeg, 46f) : maxSteeringAngleDeg;
            float maxSteerRad = activeMaxSteerDeg * Mathf.Deg2Rad;
            float speedRatio = Mathf.Clamp01(currentForwardSpeed / Mathf.Max(1f, cruiseSpeed));
            float maxAllowedSteer = (_isOvertaking || effectiveSharpness > 20f || hasDynamicNearby || _postEscapeTimer > 0f)
                ? maxSteerRad
                : Mathf.Lerp(maxSteerRad, maxSteerRad * 0.35f, speedRatio);

            float bestScore = float.NegativeInfinity;
            float bestV = 0f;
            float bestW = 0f;
            bool bestAvoidedDynamic = false;
            bool foundSafeTrajectory = false;

            float activeHeadingWeight = isTightUTurn ? 1.6f : headingWeight;
            float activePathWeight = _isOvertaking ? 2.05f : (isTightUTurn ? 1.4f : (hasDynamicNearby ? 0.90f : pathTrackWeight));
            float activeClearanceWeight = isTightUTurn ? 0.25f : clearanceWeight;
            float activeVelWeight = isTightUTurn
                ? 1.6f
                : ((_isOvertaking || (!approachingTailgateOrBrakeLimit && !hasPedestrianNearby && effectiveSharpness < 18f))
                    ? velocityWeight * 1.30f
                    : velocityWeight);
            float activeSteerSmoothWeight = isTightUTurn ? 0.25f : steerSmoothWeight;
            float reqClearance = isTightUTurn ? 0.06f : 0.14f;
            float ldPP = Mathf.Max(2.8f, toTarget.magnitude);
            float alphaPP = signedAngleDiffDeg * Mathf.Deg2Rad;
            bool allowClearanceRecovery = currentForwardSpeed < 1.1f;

            const int vSteps = 5;
            const int ppExtraCount = 5;
            for (int iv = 0; iv <= vSteps; iv++)
            {
                float v = Mathf.Lerp(minV, maxV, (float)iv / vSteps);
                if (v < 0.25f) continue;

                float maxWAtV = Mathf.Max(0.25f, (v / wheelbase) * Mathf.Tan(maxSteerRad));
                float maxAllowedWAtV = Mathf.Max(0.25f, (v / wheelbase) * Mathf.Tan(maxAllowedSteer));
                float wPP = Mathf.Clamp((v * 2f * Mathf.Sin(alphaPP)) / ldPP, -maxAllowedWAtV, maxAllowedWAtV);

                int totalCandidates = effectiveSharpness > 25f ? SteerFractions.Length + ppExtraCount : SteerFractions.Length;
                for (int isIdx = 0; isIdx < totalCandidates; isIdx++)
                {
                    float w;
                    if (isIdx < SteerFractions.Length)
                    {
                        float steerRad = SteerFractions[isIdx] * maxSteerRad;
                        if (Mathf.Abs(steerRad) > maxAllowedSteer) continue;
                        w = (v / wheelbase) * Mathf.Tan(steerRad);
                    }
                    else
                    {
                        int pIdx = isIdx - SteerFractions.Length;
                        float offset = pIdx == 0 ? 0f : (pIdx == 1 ? 0.06f : (pIdx == 2 ? -0.06f : (pIdx == 3 ? 0.14f : -0.14f)));
                        w = Mathf.Clamp(wPP + offset, -maxAllowedWAtV, maxAllowedWAtV);
                    }

                    if (!isTightUTurn && state.leftBlocked && w > 0.25f) continue;
                    if (!isTightUTurn && state.rightBlocked && w < -0.25f) continue;

                    EvaluateTrajectoryDynamic(state.position2D, state.headingRad, v, w, staticPredictTime, dynamicPredictTime,
                        _filteredStatic, state.dynamicObstacles, trackedVehicles, false,
                        out float startClearance, out float minBodyClearance, out float endBodyClearance, out float impactArcDist, out bool nearDynamic);

                    bool isEscapingGrazing = allowClearanceRecovery &&
                                             minBodyClearance > -0.18f &&
                                             endBodyClearance > startClearance + 0.02f;

                    if (minBodyClearance <= reqClearance && !isEscapingGrazing) continue;

                    if (impactArcDist < float.PositiveInfinity && !isEscapingGrazing)
                    {
                        float stoppingDist = (v * v) / (2f * maxBrake) + 0.35f;
                        if (impactArcDist < stoppingDist) continue;
                    }

                    foundSafeTrajectory = true;

                    float endHeading = state.headingRad + w * staticPredictTime;
                    Vector2 endPos = PredictEndPosition(state.position2D, state.headingRad, v, w, staticPredictTime);

                    Vector2 endToTarget = activeLookahead - endPos;
                    float endTargetAngle = Mathf.Atan2(endToTarget.y, endToTarget.x);
                    float endAngleDiff = Mathf.Abs(Mathf.DeltaAngle(endHeading * Mathf.Rad2Deg, endTargetAngle * Mathf.Rad2Deg)) * Mathf.Deg2Rad;
                    float headingScore = 1f - (endAngleDiff / Mathf.PI);

                    Vector2 segAB = activeLookahead - activePathPoint;
                    float segLenSq = segAB.sqrMagnitude;
                    float segT = segLenSq > 0.0001f ? Mathf.Clamp01(Vector2.Dot(endPos - activePathPoint, segAB) / segLenSq) : 0f;
                    float cte = Vector2.Distance(endPos, activePathPoint + segAB * segT);
                    float pathTrackScore = 1f - Mathf.Clamp01(cte / 5.5f);

                    float clearanceScore = Mathf.Clamp01(Mathf.Max(minBodyClearance, endBodyClearance) / 1.5f);

                    float apexHugPenalty = (!isTightUTurn && effectiveSharpness > 48f && minBodyClearance < 0.72f)
                        ? Mathf.Pow((0.72f - Mathf.Max(0f, minBodyClearance)) / 0.72f, 2f) * 2.2f
                        : 0f;

                    float velocityScore = isTightUTurn
                        ? v / Mathf.Max(1f, maxV)
                        : v / activeMaxSpeed;
                    float steerChangeNorm = Mathf.Clamp01(Mathf.Abs(w - prevAngularW) / 1.8f);
                    float steerSmoothScore = 1f - steerChangeNorm;
                    float ppScore = isTightUTurn
                        ? 3.8f * (1f - Mathf.Clamp01(Mathf.Abs(w - wPP) / maxWAtV))
                        : 0f;

                    float totalScore = activeHeadingWeight * headingScore +
                                       activePathWeight * pathTrackScore +
                                       activeClearanceWeight * clearanceScore +
                                       activeVelWeight * velocityScore +
                                       activeSteerSmoothWeight * steerSmoothScore +
                                       ppScore -
                                       apexHugPenalty;

                    if (totalScore > bestScore)
                    {
                        bestScore = totalScore;
                        bestV = v;
                        bestW = w;
                        bestAvoidedDynamic = nearDynamic;
                    }
                }
            }

            if (!foundSafeTrajectory)
            {
                _zeroSpeedStuckTimer += dt;

                if (IsWaitingForTraffic || (hasLeadVehicle && !_isOvertaking && leadGap < effectiveFollowDist + 1.2f))
                {
                    _zeroSpeedStuckTimer = 0f;
                    return new VelocityCommand
                    {
                        linearV = 0f,
                        angularW = Mathf.MoveTowards(prevAngularW, 0f, 2.5f * dt),
                        emergencyStop = false,
                        missionState = MissionState.DynamicAvoidance,
                        stateReason = hasCrossTrafficAhead
                            ? "KAVŞAK ÇAPRAZ TRAFİK BEKLENİYOR"
                            : $"TAMPON / TAKİP SINIRINDA DURDU ({leadGap:F1}m)"
                    };
                }

                float flankSign = turnSign;
                if (state.leftBlocked && !state.rightBlocked) flankSign = -1f;
                else if (state.rightBlocked && !state.leftBlocked) flankSign = 1f;

                float flankSpeed = 2.1f;
                float[] flankFractions = { flankSign * 0.85f, -flankSign * 0.85f, flankSign * 1.0f, -flankSign * 1.0f };
                float bestFlankClearance = float.NegativeInfinity;
                float chosenFlankW = (flankSpeed / wheelbase) * Mathf.Tan(flankSign * 0.85f * maxSteerRad);

                for (int i = 0; i < flankFractions.Length; i++)
                {
                    float wCand = (flankSpeed / wheelbase) * Mathf.Tan(flankFractions[i] * maxSteerRad);
                    EvaluateTrajectoryDynamic(state.position2D, state.headingRad, flankSpeed, wCand, staticPredictTime, dynamicPredictTime,
                        _filteredStatic, state.dynamicObstacles, trackedVehicles, false, out _, out float c, out _, out _, out _);
                    if (c > bestFlankClearance)
                    {
                        bestFlankClearance = c;
                        chosenFlankW = wCand;
                    }
                }

                if (state.forwardObstacleDist > 0.55f && bestFlankClearance > 0.02f)
                {
                    _arcManeuverTimer = 0.65f;
                    _arcManeuverV = flankSpeed;
                    _arcManeuverW = chosenFlankW;
                    _zeroSpeedStuckTimer = 0f;

                    return new VelocityCommand
                    {
                        linearV = _arcManeuverV,
                        angularW = _arcManeuverW,
                        emergencyStop = false,
                        missionState = MissionState.ArcFlank,
                        stateReason = "ENGEL ETRAFINDA YAY MANEVRASI"
                    };
                }

                if (_zeroSpeedStuckTimer > 0.45f && state.forwardObstacleDist > 1.6f)
                {
                    float alignSteer = Mathf.Clamp(signedAngleDiffDeg / maxSteeringAngleDeg, -0.75f, 0.75f) * maxSteerRad;
                    float creepV = 1.8f;
                    float creepW = (creepV / wheelbase) * Mathf.Tan(alignSteer);
                    return new VelocityCommand
                    {
                        linearV = creepV,
                        angularW = creepW,
                        emergencyStop = false,
                        missionState = MissionState.Cornering,
                        stateReason = "ŞERİT HİZALAMA ÇIKIŞI"
                    };
                }

                return new VelocityCommand
                {
                    linearV = 0f,
                    angularW = Mathf.MoveTowards(prevAngularW, 0f, 2.5f * dt),
                    emergencyStop = true,
                    missionState = MissionState.DynamicAvoidance,
                    stateReason = "ENGEL BEKLEME / KURTARMA HAZIRLIĞI"
                };
            }

            _zeroSpeedStuckTimer = 0f;

            MissionState mState = MissionState.Cruising;
            string status = "NORMAL SEYİR";
            if (_isOvertaking)
            {
                mState = MissionState.DynamicAvoidance;
                status = $"SOLLAMA MANEVRASI (Ofset: +{_activeOvertakeOffset:F1}m)";
            }
            else if (hasLeadVehicle && approachingTailgateOrBrakeLimit)
            {
                mState = MissionState.DynamicAvoidance;
                status = !isSafeStraightForOvertake
                    ? $"YAKIN TAKİP — KAVŞAK / VİRAJ ({leadGap:F1}m)"
                    : $"FREN / TAKİP UYUMU (Boşluk: {leadGap:F1}m | Ön: {leadSpeed:F1} m/s)";
            }
            else if (bestAvoidedDynamic && hasPedestrianNearby && !_isOvertaking)
            {
                mState = MissionState.DynamicAvoidance;
                status = "YAYA KORUMASI";
            }
            else if (effectiveSharpness > 38f || state.forwardObstacleDist < 4.5f)
            {
                mState = MissionState.Cornering;
                status = "VİRAJ / SINIR KONTROLÜ";
            }

            return new VelocityCommand
            {
                linearV = bestV,
                angularW = bestW,
                emergencyStop = false,
                missionState = mState,
                stateReason = status
            };
        }

        private bool TryComputeSafeOvertakeOffset(
            Vector2 roadCenter, Vector2 egoPos, Vector2 roadFwd, Vector2 roadLeft,
            List<Vector2> staticObstacles, IReadOnlyList<TrackedVehicleInfo> vehicles,
            float leadRoadLat, out float safeOffset)
        {
            safeOffset = overtakeLaneOffset;

            float minLeftWallLat = 6.5f;
            if (staticObstacles != null)
            {
                for (int i = 0; i < staticObstacles.Count; i++)
                {
                    Vector2 rel = staticObstacles[i] - roadCenter;
                    float lon = Vector2.Dot(rel, roadFwd);
                    float lat = Vector2.Dot(rel, roadLeft);

                    if (lon > 2.0f && lon < 24.0f && lat > -1.2f && lat < 1.6f)
                        return false;

                    if (lon > -2.0f && lon < 28.0f && lat >= 1.6f && lat < minLeftWallLat)
                        minLeftWallLat = lat;
                }
            }

            float maxAllowedOffset = minLeftWallLat - bodyRadius - 0.25f;
            float minRequiredOffset = leadRoadLat + bodyRadius + 1.35f;

            if (maxAllowedOffset < minRequiredOffset)
                return false;

            safeOffset = Mathf.Clamp(overtakeLaneOffset, minRequiredOffset, Mathf.Min(maxAllowedOffset, 3.45f));

            if (vehicles != null)
            {
                for (int i = 0; i < vehicles.Count; i++)
                {
                    TrackedVehicleInfo car = vehicles[i];
                    Vector2 rel = car.position - egoPos;
                    float lon = Vector2.Dot(rel, roadFwd);
                    float roadLat = Vector2.Dot(car.position - roadCenter, roadLeft);

                    if (roadLat > 1.1f && roadLat < 6.8f)
                    {
                        float alongVel = Vector2.Dot(car.velocity, roadFwd);
                        float closingSpeed = Mathf.Max(6f, maxSpeed) - alongVel;
                        bool isOncoming = alongVel < -0.5f;
                        float reqClearLon = isOncoming
                            ? Mathf.Max(42.0f, closingSpeed * 2.8f)
                            : Mathf.Max(26.0f, closingSpeed * 2.1f);
                        if (lon > -10.0f && lon < reqClearLon)
                            return false;
                    }
                }
            }

            return true;
        }

        private bool IsPassingOrClearingVehicle(
            PerceptionSnapshot state, Vector2 roadFwd, Vector2 roadLeft, IReadOnlyList<TrackedVehicleInfo> vehicles)
        {
            if (vehicles == null) return false;
            for (int i = 0; i < vehicles.Count; i++)
            {
                TrackedVehicleInfo car = vehicles[i];
                float headingDiff = Mathf.Abs(Mathf.DeltaAngle(state.headingRad * Mathf.Rad2Deg, car.headingRad * Mathf.Rad2Deg));
                if (headingDiff > 30f) continue;

                Vector2 rel = car.position - state.position2D;
                float lon = Vector2.Dot(rel, roadFwd);
                float lat = Vector2.Dot(rel, roadLeft);

                float frontOverlapThreshold = frontCircleOffset + car.halfLength + 0.6f;
                float rearClearThreshold = -(1.5f + car.halfLength + 5.8f);

                if (lat < -0.8f && lat > -4.8f && lon > rearClearThreshold && lon < frontOverlapThreshold)
                    return true;
            }
            return false;
        }

        private VelocityCommand ComputeReverseControl(
            PerceptionSnapshot state, Vector2 reverseTarget, Vector2 segOrigin, float approachSpeedCap,
            float desiredFrontHeadingRad, float prevAngularW,
            float rearMinDist, bool rearLeftBlocked, bool rearCenterBlocked, bool rearRightBlocked,
            IReadOnlyList<TrackedVehicleInfo> trackedVehicles)
        {
            if (rearCenterBlocked || rearMinDist < 0.55f)
            {
                return new VelocityCommand
                {
                    linearV = 0f,
                    angularW = 0f,
                    emergencyStop = true,
                    missionState = MissionState.ReverseEscape,
                    stateReason = $"ARKA PARK SENSÖRÜ DURDU ({rearMinDist:F2}m)"
                };
            }

            FilterStaticObstacles(state.position2D, state.staticObstaclePoints2D, 1.0f);

            float bestScore = float.NegativeInfinity;
            float bestV = 0f;
            float bestW = 0f;
            bool found = false;

            float maxSteerRad = maxSteeringAngleDeg * Mathf.Deg2Rad;
            float predictHorizon = 0.85f;

            Vector2 toTarget = reverseTarget - state.position2D;
            float distToTarget = toTarget.magnitude;
            float fallbackFrontHeading = toTarget.sqrMagnitude > 0.001f
                ? Mathf.Atan2(-toTarget.y, -toTarget.x)
                : state.headingRad;
            float targetFrontHeading = float.IsNaN(desiredFrontHeadingRad) ? fallbackFrontHeading : desiredFrontHeadingRad;

            float vAbs = Mathf.Min(maxReverseSpeed, Mathf.Min(approachSpeedCap,
                Mathf.Max(0.8f, 0.9f * Mathf.Sqrt(2f * 1.5f * Mathf.Max(0f, distToTarget - 0.4f)))));
            if (rearMinDist < 2.5f)
                vAbs *= Mathf.Clamp((rearMinDist - 0.55f) / 2.0f, 0.5f, 1f);
            vAbs = Mathf.Max(0.35f, vAbs);

            float thetaBack = state.headingRad + Mathf.PI;
            float ld = Mathf.Max(1.5f, distToTarget);
            float targetAngle = distToTarget > 0.01f ? Mathf.Atan2(toTarget.y, toTarget.x) : thetaBack;
            float alphaRad = Mathf.DeltaAngle(thetaBack * Mathf.Rad2Deg, targetAngle * Mathf.Rad2Deg) * Mathf.Deg2Rad;
            float maxWAtV = (vAbs * Mathf.Tan(maxSteerRad)) / wheelbase;
            float wPP = Mathf.Clamp((vAbs * 2f * Mathf.Sin(alphaRad)) / ld, -maxWAtV, maxWAtV);

            float[] ppOffsets = { 0f, 0.12f, -0.12f, 0.25f, -0.25f, 0.45f, -0.45f };
            float[] ppSpeeds = { -vAbs, -0.6f * vAbs };

            for (int iv = 0; iv < ppSpeeds.Length; iv++)
            {
                float v = ppSpeeds[iv];
                float reqStoppingDist = (v * v) / (2f * maxBrake) + 0.55f;
                float speedScale = Mathf.Abs(v) / vAbs;

                for (int io = 0; io < ppOffsets.Length; io++)
                {
                    float w = Mathf.Clamp(wPP * speedScale + ppOffsets[io], -maxWAtV, maxWAtV);
                    EvaluateReverseCandidate(
                        state, reverseTarget, segOrigin, targetFrontHeading, prevAngularW,
                        v, w, wPP, reqStoppingDist, predictHorizon,
                        rearLeftBlocked, rearRightBlocked, trackedVehicles,
                        ref found, ref bestScore, ref bestV, ref bestW);
                }
            }

            // Yedek tam direksiyon yay taraması (-vAbs hızında)
            float fullReqStopping = (vAbs * vAbs) / (2f * maxBrake) + 0.55f;
            for (int iw = 0; iw < ReverseSteerFractions.Length; iw++)
            {
                float w = (-vAbs / wheelbase) * Mathf.Tan(ReverseSteerFractions[iw] * maxSteerRad);
                EvaluateReverseCandidate(
                    state, reverseTarget, segOrigin, targetFrontHeading, prevAngularW,
                    -vAbs, w, wPP, fullReqStopping, predictHorizon,
                    rearLeftBlocked, rearRightBlocked, trackedVehicles,
                    ref found, ref bestScore, ref bestV, ref bestW);
            }

            if (!found)
            {
                return new VelocityCommand
                {
                    linearV = 0f,
                    angularW = 0f,
                    emergencyStop = true,
                    missionState = MissionState.ReverseEscape,
                    stateReason = "ARKA PARK SENSÖRÜ — ENGEL"
                };
            }

            return new VelocityCommand
            {
                linearV = bestV,
                angularW = bestW,
                emergencyStop = false,
                missionState = MissionState.ReverseEscape,
                stateReason = "GERİ VİTES MANEVRASI"
            };
        }

        private void EvaluateReverseCandidate(
            PerceptionSnapshot state, Vector2 reverseTarget, Vector2 segOrigin, float targetFrontHeading, float prevAngularW,
            float v, float w, float wPP, float reqStoppingDist, float predictHorizon,
            bool rearLeftBlocked, bool rearRightBlocked, IReadOnlyList<TrackedVehicleInfo> trackedVehicles,
            ref bool found, ref float bestScore, ref float bestV, ref float bestW)
        {
            if (rearLeftBlocked && w < -0.15f) return;
            if (rearRightBlocked && w > 0.15f) return;

            EvaluateTrajectoryDynamic(state.position2D, state.headingRad, v, w, predictHorizon, predictHorizon,
                _filteredStatic, state.dynamicObstacles, trackedVehicles, false,
                out _, out float minClearance, out _, out float impactArcDist, out _);

            if (minClearance <= 0.12f) return;
            if (impactArcDist < reqStoppingDist) return;

            found = true;
            Vector2 endPos = PredictEndPosition(state.position2D, state.headingRad, v, w, predictHorizon);
            float endHeading = state.headingRad + w * predictHorizon;

            float crossTrack = PointToLineDist(endPos, segOrigin, reverseTarget);
            float distToTarget = Vector2.Distance(endPos, reverseTarget);
            float headingErrRad = Mathf.Abs(Mathf.DeltaAngle(endHeading * Mathf.Rad2Deg, targetFrontHeading * Mathf.Rad2Deg)) * Mathf.Deg2Rad;
            float headingAlignScore = (1f - (headingErrRad / Mathf.PI)) * 2.0f;
            float clearanceScore = Mathf.Clamp01(minClearance / 1.2f) * 0.9f;
            float smoothScore = (1f - Mathf.Clamp01(Mathf.Abs(w - prevAngularW) / 2.0f)) * 0.25f;
            float ppBonus = (1f - Mathf.Clamp01(Mathf.Abs(w - wPP) / 0.6f)) * 0.6f;

            float score = -1.6f * crossTrack - 1.2f * distToTarget + headingAlignScore + clearanceScore + smoothScore + ppBonus;

            if (score > bestScore)
            {
                bestScore = score;
                bestV = v;
                bestW = w;
            }
        }

        private static float PointToLineDist(Vector2 p, Vector2 a, Vector2 b)
        {
            Vector2 ab = b - a;
            float len = ab.magnitude;
            if (len < 0.001f) return Vector2.Distance(p, b);
            return Mathf.Abs(ab.x * (p.y - a.y) - ab.y * (p.x - a.x)) / len;
        }

        private void FilterStaticObstacles(Vector2 vehiclePos, List<Vector2> rawObstacles, float predictTime)
        {
            _filteredStatic.Clear();
            if (rawObstacles == null || rawObstacles.Count == 0) return;

            float maxReach = Mathf.Max(32.0f, maxSpeed * predictTime + frontCircleOffset + bodyRadius + 1.2f);
            float maxReachSq = maxReach * maxReach;
            const float minPointSpacingSq = 0.09f;

            Vector2 lastAccepted = new Vector2(float.NaN, float.NaN);

            for (int i = 0; i < rawObstacles.Count; i++)
            {
                Vector2 pt = rawObstacles[i];
                float dx = pt.x - vehiclePos.x;
                float dy = pt.y - vehiclePos.y;
                if (dx * dx + dy * dy > maxReachSq) continue;

                if (!float.IsNaN(lastAccepted.x))
                {
                    float sdx = pt.x - lastAccepted.x;
                    float sdy = pt.y - lastAccepted.y;
                    if (sdx * sdx + sdy * sdy < minPointSpacingSq) continue;
                }

                _filteredStatic.Add(pt);
                lastAccepted = pt;
            }
        }

        private void EvaluateTrajectoryDynamic(
            Vector2 startPos, float startHeading, float v, float w, float staticPredictTime, float dynamicPredictTime,
            List<Vector2> staticObstacles, List<TrackedDynamicObstacle> pedestrians, IReadOnlyList<TrackedVehicleInfo> vehicles,
            bool ignoreFrontWhenReversing,
            out float startBodyClearance, out float minBodyClearance, out float endBodyClearance,
            out float impactArcDist, out bool nearDynamicObstacle)
        {
            startBodyClearance = 5.0f;
            minBodyClearance = 5.0f;
            endBodyClearance = 5.0f;
            impactArcDist = float.PositiveInfinity;
            nearDynamicObstacle = false;

            int statCount = staticObstacles.Count;
            int pedCount = pedestrians != null ? pedestrians.Count : 0;
            int vehCount = vehicles != null ? vehicles.Count : 0;
            if (statCount == 0 && pedCount == 0 && vehCount == 0) return;

            float activeRearOffset = v < 0f ? Mathf.Min(rearCircleOffset, -0.55f) : rearCircleOffset;
            startBodyClearance = ComputeInstantClearance(
                startPos.x, startPos.y, startHeading, 0f, activeRearOffset, ignoreFrontWhenReversing,
                staticObstacles, pedestrians, vehicles, out _);

            float x = startPos.x;
            float y = startPos.y;
            float theta = startHeading;
            float traveledArc = 0f;
            float minDist = 5.0f;
            float lastStepClear = startBodyClearance;

            float maxTime = Mathf.Max(staticPredictTime, dynamicPredictTime);
            int steps = Mathf.Max(2, Mathf.CeilToInt(maxTime / simDt));

            for (int s = 1; s <= steps; s++)
            {
                float simTime = s * simDt;
                theta += w * simDt;
                float stepDist = v * simDt;
                x += stepDist * Mathf.Cos(theta);
                y += stepDist * Mathf.Sin(theta);
                traveledArc += Mathf.Abs(stepDist);

                bool checkStatic = simTime <= staticPredictTime + 0.01f;
                float stepClear = ComputeInstantClearance(
                    x, y, theta, simTime, activeRearOffset, ignoreFrontWhenReversing,
                    checkStatic ? staticObstacles : null, pedestrians, vehicles, out bool stepNearDyn);

                if (stepNearDyn) nearDynamicObstacle = true;
                if (stepClear < minDist) minDist = stepClear;
                if (stepClear <= 0.04f && traveledArc < impactArcDist)
                    impactArcDist = traveledArc;

                lastStepClear = stepClear;
            }

            minBodyClearance = minDist;
            endBodyClearance = lastStepClear;
        }

        private float ComputeInstantClearance(
            float x, float y, float theta, float simTime, float activeRearOffset, bool ignoreFrontWhenReversing,
            List<Vector2> staticObstacles, List<TrackedDynamicObstacle> pedestrians, IReadOnlyList<TrackedVehicleInfo> vehicles,
            out bool nearDynamic)
        {
            nearDynamic = false;
            float minDist = 5.0f;

            float cosT = Mathf.Cos(theta);
            float sinT = Mathf.Sin(theta);
            float rearX = x + cosT * activeRearOffset;
            float rearY = y + sinT * activeRearOffset;
            float midX = x + cosT * midCircleOffset;
            float midY = y + sinT * midCircleOffset;
            float frontX = x + cosT * frontCircleOffset;
            float frontY = y + sinT * frontCircleOffset;

            if (staticObstacles != null)
            {
                for (int i = 0; i < staticObstacles.Count; i++)
                {
                    Vector2 obs = staticObstacles[i];
                    float dSqR = (obs.x - rearX) * (obs.x - rearX) + (obs.y - rearY) * (obs.y - rearY);
                    float dSqM = (obs.x - midX) * (obs.x - midX) + (obs.y - midY) * (obs.y - midY);
                    float minCircleSq = dSqR < dSqM ? dSqR : dSqM;

                    if (!ignoreFrontWhenReversing)
                    {
                        float dSqF = (obs.x - frontX) * (obs.x - frontX) + (obs.y - frontY) * (obs.y - frontY);
                        if (dSqF < minCircleSq) minCircleSq = dSqF;
                    }

                    float clear = Mathf.Sqrt(minCircleSq) - bodyRadius;
                    if (clear < minDist) minDist = clear;
                }
            }

            if (pedestrians != null)
            {
                for (int d = 0; d < pedestrians.Count; d++)
                {
                    TrackedDynamicObstacle ped = pedestrians[d];
                    Vector2 predObs = ped.position + ped.velocity * simTime;
                    float pedInflation = ped.radius + 0.85f;

                    float dR = Vector2.Distance(predObs, new Vector2(rearX, rearY)) - pedInflation;
                    float dM = Vector2.Distance(predObs, new Vector2(midX, midY)) - pedInflation;
                    float minCircle = Mathf.Min(dR, dM);

                    if (!ignoreFrontWhenReversing)
                    {
                        float dF = Vector2.Distance(predObs, new Vector2(frontX, frontY)) - pedInflation;
                        if (dF < minCircle) minCircle = dF;
                    }

                    float clear = minCircle - bodyRadius;
                    if (clear < 2.2f) nearDynamic = true;
                    if (clear < minDist) minDist = clear;
                }
            }

            if (vehicles != null)
            {
                for (int c = 0; c < vehicles.Count; c++)
                {
                    TrackedVehicleInfo car = vehicles[c];
                    Vector2 predCenter = car.position + car.velocity * simTime;
                    Vector2 carFwd = new Vector2(Mathf.Cos(car.headingRad), Mathf.Sin(car.headingRad));
                    float offset = Mathf.Max(0.8f, car.halfLength - car.radius);

                    Vector2 carRear = predCenter - carFwd * offset;
                    Vector2 carFront = predCenter + carFwd * offset;
                    float vehInflation = car.radius + 0.32f;

                    float clear = MinCirclePairDist(rearX, rearY, midX, midY, frontX, frontY, ignoreFrontWhenReversing, carRear, carFront) - vehInflation - bodyRadius;
                    if (clear < minDist) minDist = clear;
                }
            }

            return minDist;
        }

        private static float MinCirclePairDist(
            float rX, float rY, float mX, float mY, float fX, float fY, bool ignoreFront, Vector2 targetA, Vector2 targetB)
        {
            float dSq = Mathf.Min(
                PointToSegmentDistSq(new Vector2(rX, rY), targetA, targetB),
                PointToSegmentDistSq(new Vector2(mX, mY), targetA, targetB));

            if (!ignoreFront)
            {
                float dFSq = PointToSegmentDistSq(new Vector2(fX, fY), targetA, targetB);
                if (dFSq < dSq) dSq = dFSq;
            }
            return Mathf.Sqrt(dSq);
        }

        private static float PointToSegmentDistSq(Vector2 p, Vector2 a, Vector2 b)
        {
            Vector2 ab = b - a;
            float lenSq = ab.sqrMagnitude;
            if (lenSq < 0.0001f) return (p - a).sqrMagnitude;
            float t = Mathf.Clamp01(Vector2.Dot(p - a, ab) / lenSq);
            return (p - (a + ab * t)).sqrMagnitude;
        }

        private static Vector2 PredictEndPosition(Vector2 startPos, float startHeading, float v, float w, float totalTime)
        {
            float x = startPos.x;
            float y = startPos.y;
            float theta = startHeading;
            float dt = 0.11f;
            int steps = Mathf.Max(1, Mathf.CeilToInt(totalTime / dt));
            for (int s = 0; s < steps; s++)
            {
                theta += w * dt;
                x += v * Mathf.Cos(theta) * dt;
                y += v * Mathf.Sin(theta) * dt;
            }
            return new Vector2(x, y);
        }
    }
}
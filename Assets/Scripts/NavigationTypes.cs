using System;
using System.Collections.Generic;
using UnityEngine;

namespace DRZN
{
    public enum PlannerAlgorithmMode
    {
        HybridAStar = 0,
        GridAStar = 1,
        GridDijkstra = 2
    }

    public enum GridConnectivity
    {
        FourWay = 4,
        EightWay = 8
    }

    public enum LaneCellType : byte
    {
        Blocked = 0,
        Lane = 1,
        Intersection = 2,
        DeadEnd = 3,
        Free = 4,
        Offroad = 5
    }

    public enum DynamicBehaviorType
    {
        Crossing = 0,
        HeadOn = 1,
        CorridorPatrol = 2,
        SuddenStop = 3
    }

    public enum MissionState
    {
        Idle,
        Planning,
        Cruising,
        Cornering,
        DynamicAvoidance,
        ArcFlank,
        ReverseEscape,
        GoalReached,
        FailedNoPath,
        FailedCollision
    }

    [Serializable]
    public struct PathWaypoint
    {
        public Vector3 position;
        public bool isReverse;
        public float curvatureDeg;
    }

    [Serializable]
    public class AlgorithmBenchmarkEntry
    {
        public string algorithmName;
        public bool success;
        public float pathLengthMeters;
        public float pathCost;
        public int expandedNodes;
        public double computationTimeMs;
        public string note;
    }

    [Serializable]
    public class HybridPathPlanResult
    {
        public bool success;
        public List<PathWaypoint> waypoints;
        public float pathLengthMeters;
        public int expandedNodes;
        public double computationTimeMs;
        public string statusMessage;
        public List<AlgorithmBenchmarkEntry> p1Comparisons;
    }

    public struct TrackedDynamicObstacle
    {
        public Vector2 position;
        public Vector2 velocity;
        public float radius;
    }

    public struct PerceptionSnapshot
    {
        public Vector2 position2D;
        public float headingRad;
        public float currentSpeed;
        public float minObstacleDist;
        public float forwardObstacleDist;
        public float frontTTC;
        public bool leftBlocked;
        public bool rightBlocked;
        public List<Vector2> staticObstaclePoints2D;
        public List<TrackedDynamicObstacle> dynamicObstacles;
    }

    public struct VelocityCommand
    {
        public float linearV;
        public float angularW;
        public bool emergencyStop;
        public MissionState missionState;
        public string stateReason;
    }

    [Serializable]
    public class MissionMetrics
    {
        public string scenarioName = "Serbest Sürüş";
        public int randomSeed = 42;
        public bool completed;
        public bool goalReached;
        public int collisionCount;
        public int safetyViolationCount;
        public int emergencyStopCount;
        public int replanCount;
        public float minClearanceObserved = float.PositiveInfinity;
        public float elapsedSeconds;
        public float traveledMeters;
        public float visionMaskIoU = 1f;
        public double lastPlanTimeMs;
        public int lastExpandedNodes;
        public float wrongWaySeconds;
    }
}
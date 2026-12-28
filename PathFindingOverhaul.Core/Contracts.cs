using System.Numerics;

namespace PathFindingOverhaul;

[Flags]
public enum NavSegmentFlags : ushort
{
    None = 0, Ladder = 1, Interaction = 2, Gate = 4,
    Transition = 8, ForcedMovement = 16, PauseCandidate = 32
}

/// <summary>Incoming edge at Node. Only Ladder | PauseCandidate permits considering a pause
/// strictly between the normalized endpoints, subject to live validation.</summary>
public readonly record struct NavSegmentConstraint(int Node, NavSegmentFlags Flags, ushort? LadderId,
    float PauseFrom, float PauseTo);

public enum NavQueryType : byte { Humanoid, Creature, Vessel }
public enum NavQueryKind : byte { ProjectPoint, CanTraverse, IsReachable, GetPathCost, FindPath, QueryLocalMesh }
public enum NavQueryMode : byte { LowLatency, Throughput }
public enum NavQueryStatus : byte
{
    Success, NotReady, InvalidInput, NoProjection, Unreachable, QueueFull, BudgetExceeded,
    Cancelled, RoundEnded, InternalError, InProgress, QueueTimeout, Expired, Busy, ResourceLimit
}
public enum NavOperation : byte { None, Manual, Button, Controller, Ladder, WaitForDoor }
[Flags]
public enum NavDestruction : byte
{
    None = 0, Door = 1, Wall = 2, Item = 4, LevelWall = 8, LevelObject = 16,
    All = Door | Wall | Item | LevelWall | LevelObject
}

/// <summary>Signed offsets in display units, positive Y up.</summary>
public readonly record struct NavBounds(float Left, float Bottom, float Right, float Top)
{
    internal Vector2 Low => new(Left, Bottom);
    internal Vector2 High => new(Right, Top);
    internal bool Valid => Left < Right && Bottom < Top && float.IsFinite(Left + Bottom + Right + Top)
        && Low.LengthSquared() < 1e12f && High.LengthSquared() < 1e12f;
    internal NavBounds Expand(float margin) => new(Left - margin, Bottom - margin, Right + margin, Top + margin);
    internal static NavBounds Centered(Vector2 size) => new(-size.X/2, -size.Y/2, size.X/2, size.Y/2);
}

public readonly record struct NavQueryProfile(NavQueryType Type)
{
    public float Width { get; init; }
    public float Height { get; init; }
    public Vector2 GroundedSize { get; init; }
    public Vector2 SwimSize { get; init; }
    public Vector2 CrouchSize { get; init; }
    public float GroundCenterHeight { get; init; }
    public float CrouchCenterHeight { get; init; }
    public bool CanWalk { get; init; }
    public bool CanSwim { get; init; }
    public bool CanCrouch { get; init; }
    public bool CanInteract { get; init; }
    public bool CanOpenDoors { get; init; }
    public bool CanUseButtons { get; init; }
    public bool CanUseControllers { get; init; }
    public bool CanClimb { get; init; }
    public float InteractionRange { get; init; }
    public string? Species { get; init; }
    public NavBounds Bounds { get; init; }
    public NavBounds? DockedBounds { get; init; }
    public ushort? VesselId { get; init; }
    public float SafetyMargin { get; init; }
    /// <summary>Display units. Null leaves the corresponding landing unrestricted.</summary>
    public float? MaxSafeDrop { get; init; }
    public float? MaxSafePlatformDrop { get; init; }
    public bool AllowForcedDrops { get; init; }
    /// <summary>Walking creatures only. Open shafts may be used downhill without selecting a ladder.</summary>
    public bool CanDescendShaft { get; init; }
}

public readonly record struct NavQueryRequest(NavQueryKind Kind, NavQueryProfile Profile,
    Vector2 Start, Vector2 End = default, float Radius = 256, int MaxFaces = 512)
{
    /// <summary>Skip these passages in route and mesh queries. Use the door item ID or the gap ID for a doorless opening.</summary>
    public System.Collections.Immutable.ImmutableArray<ushort> ExcludedPassages { get; init; }

    /// <summary>Optional live hull for retained route validation and repair. Supply only for a
    /// humanoid settled on a dry, level deck, outside ladders, stairs and docking passages.</summary>
    public ushort? GroundedHullId { get; init; }

    public bool KeepRoute { get; init; }
    /// <summary>FindPath may end at a closed door for a live trigger attempt.</summary>
    public bool AllowDoorWait { get; init; }
    public long RequestId { get; init; }
    public NavDestruction AllowedDestruction { get; init; }
}

public sealed record NavQueryOptions(NavQueryMode Mode = NavQueryMode.LowLatency,
    int MaxExpansions = 0, TimeSpan Timeout = default);

public sealed record NavQuerySettings(int Workers = 0, int QueueCapacity = 256,
    int MaxRetainedFrames = 16, int ChunkSize = 16, SearchLimits? Searches = null);

public readonly record struct NavInteraction(NavOperation Method, Vector2 Position, ushort ObjectId, ushort PassageId);
/// <summary>One proposed target. Terrain has no entity ID. Only structural walls have a section index.</summary>
public sealed record NavDestructionTarget(NavDestruction Kind, ushort? EntityId, int? Section, Vector2 AimPoint);
public readonly record struct NavPathNode(Vector2 Position, long FaceId, NavTag Tags, NavAction Action,
    ushort? SubmarineId, ushort? HullId, NavInteraction? Interaction, float Cost)
{
    public ushort? DropPlatformId { get; init; }
    public bool ForcedDrop { get; init; }
}
public readonly record struct NavMeshEdge(long ToFaceId, Vector2 A, Vector2 B, bool Traversable,
    NavAction Action, NavInteraction? Interaction, ushort? PassageId)
{
    /// <summary>The receiving passage of a docking edge, even if the hatch is already open.</summary>
    public ushort? ArrivalPassageId { get; init; }
}
public readonly record struct NavMeshFace(long FaceId, Vector2 A, Vector2 B, Vector2 C, NavTag Tags,
    ushort? SubmarineId, ushort? HullId, bool Traversable, IReadOnlyList<NavMeshEdge> Edges);

public sealed record NavQueryResult(NavQueryStatus Status, long RoundId, long SubmitFrame, long SnapshotFrame)
{
    public RouteHandle? Route { get; internal set; }
    public int Expansions { get; internal set; }
    public long RequestId { get; internal set; }
    public bool Success => Status == NavQueryStatus.Success;
    /// <summary>When present, Point, Cost and Path end at the working position. Requery after clearing.</summary>
    public NavDestructionTarget? DestructionTarget { get; init; }
    public bool RequiresDoorWait => Path.Count > 0 && Path[^1].Interaction?.Method == NavOperation.WaitForDoor;
    public bool IsPartial => DestructionTarget != null || RequiresDoorWait;
    public Vector2? Point { get; init; }
    public float Cost { get; init; } = float.PositiveInfinity;
    public IReadOnlyList<NavPathNode> Path { get; init; } = Array.Empty<NavPathNode>();
    public IReadOnlyList<NavMeshFace> Faces { get; init; } = Array.Empty<NavMeshFace>();
    public bool Truncated { get; init; }
}

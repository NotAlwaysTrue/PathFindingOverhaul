using Barotrauma;
using Barotrauma.Items.Components;
using Barotrauma.Networking;
using Barotrauma.Plugins;

namespace PathFindingOverhaul;

internal static class NavigationSettings
{
    // Preserve the identifiers used by existing player and server settings.
    internal const string SettingPrefix = "PathFindingRework.";
    private const string TimingHint = " Takes effect next round. In multiplayer, change this in the lobby.";

    private static bool CanEdit(ISetting setting, Client? client)
    {
        if (GameMain.NetworkMember == null) { return true; }
        // Only order selection can change without rebuilding the round's navigation state.
        if (GameMain.NetworkMember.GameStarted && setting != orderScore) { return false; }
#if SERVER
        return client == null || client.Connection == GameMain.Server?.OwnerConnection ||
            client.HasPermission(ClientPermissions.ManageSettings);
#else
        return GameMain.Client?.IsServerOwner == true || client?.HasPermission(ClientPermissions.ManageSettings) == true;
#endif
    }

    private sealed class NumberSetting : IntSetting
    {
        internal NumberSetting(string key, int initial, int min, int max, string label, string description)
            : base((SettingPrefix + key).ToIdentifier(), initial, label)
        {
            ShowInUI = true;
            Range = new(min, max);
            SyncMode = SettingSyncMode.ServerAuthority;
            IsAllowedToSet = CanEdit;
            ToolTip = description;
        }

        // XML and network input can bypass the UI limits.
        internal int BoundedValue => Math.Clamp(Value, Range.X, Range.Y);

#if CLIENT
        public override void CreateUI()
        {
            base.CreateUI();
            if (NumberInput == null) { return; }
            if (ToolTip != null) { NumberInput.ToolTip = ToolTip; }
            var update = NumberInput.OnAddedToGUIUpdateList;
            NumberInput.OnAddedToGUIUpdateList = component =>
            {
                update?.Invoke(component);
                if (!core.PendingValue || !crew.PendingValue || this == breakTime && !clearObstacles.PendingValue)
                { NumberInput.Enabled = false; }
            };
        }
#endif
    }

    private sealed class Feature : BooleanSetting
    {
        internal Feature(string key, string label, string description)
            : base((SettingPrefix + key).ToIdentifier(), true, label)
        {
            ShowInUI = true;
            SyncMode = SettingSyncMode.ServerAuthority;
            IsAllowedToSet = CanEdit;
            ToolTip = description + TimingHint;
        }

#if CLIENT
        public override void CreateUI()
        {
            base.CreateUI();
            if (this == core || TickBox == null) { return; }
            var update = TickBox.OnAddedToGUIUpdateList;
            TickBox.OnAddedToGUIUpdateList = component =>
            {
                update?.Invoke(component);
                if (!core.PendingValue || this == clearObstacles && !crew.PendingValue) { TickBox.Enabled = false; }
            };
        }
#endif
    }

    private static readonly Feature core = new("NavMesh", "NavMesh Pathfinding",
        "Plan routes using the shape of rooms, passages and open water. Turn this off to use vanilla pathfinding and vanilla crew priorities.");
    private static readonly Feature environment = new("Environment", "Environmental Awareness",
        "Let crew weigh fire, flooding, water pressure and nearby threats when choosing routes and swimming positions. Turn this off to use vanilla fire, flooding and pressure penalties for routes.");
    private static readonly Feature avoidance = new("Avoidance", "Local Avoidance and Formation",
        "Steer around obstacles and other swimmers. Crew follow formations require Crew AI Improvements.");
    private static readonly Feature crew = new("Crew", "Crew AI Improvements",
        "Improve outdoor tasks, reactor selection, repairs and stuck recovery. Turn this off to keep navigation while leaving crew orders, priorities, following and task completion to the game or other mods.");
    private static readonly Feature clearObstacles = new("ClearObstacles", "Crew Can Break Doors and Walls",
        "With Crew AI Improvements enabled, bots may use carried tools or melee weapons, then ranged weapons, then explosives to clear obstructions. This can consume ammunition and damage their own submarine.");
    private static readonly NumberSetting breakTime = new("ObstacleBreakSeconds", 60, 1, 60,
        "Maximum Obstacle Breaking Time (seconds)",
        "Allow 1 to 60 seconds of active work per obstacle and task. Waiting and travel do not count. All tools and sections of a wall share the same limit." + TimingHint);
    private static readonly NumberSetting orderScore = new("OrderScore", 75, -1, 110, "Crew Order Score (-1 to 110)",
        "Requires Crew AI Improvements. Enter -1 to use each order's own score, or 0 to 110 to override it. Scores above 100 outrank vanilla emergencies. Autonomous tasks win ties. Applies at the next task selection.");
    private static readonly Feature creatures = new("Creatures", "Creature Pathfinding",
        "Use NavMesh routes for creatures indoors and when roaming, pursuing targets or fleeing in open water.");
    private static readonly Feature autopilot = new("Autopilot", "Autopilot Pathfinding",
        "Plan autopilot routes and check turns using the size of the submarine and its docked vessels.");

    internal static void Register(ISettingsService service)
    {
        foreach (var setting in new ISetting[] { core, environment, avoidance, crew, clearObstacles, breakTime, orderScore, creatures, autopilot })
        { service.RegisterSetting(setting); }
        service.RegisterSetting(NavigationCompilation.JitWarmup);
    }

    // The vanilla graph is built in the finder constructor, before its owner assigns
    // the penalty callbacks. Keep construction and dispatch on the same settings.
    internal static bool Core { get; private set; } = true;
    internal static bool Environment { get; private set; } = true;
    internal static bool Avoidance { get; private set; } = true;
    internal static bool Crew { get; private set; } = true;
    internal static bool ClearObstacles { get; private set; } = true;
    internal static int ObstacleBreakSeconds { get; private set; } = breakTime.BoundedValue;
    internal static bool Creatures { get; private set; } = true;
    internal static bool Autopilot { get; private set; } = true;

    internal static int OrderScore => orderScore.BoundedValue;

    internal static void BeginRound()
    {
        Core = core.Value;
        Environment = Core && environment.Value;
        Avoidance = Core && avoidance.Value;
        Crew = Core && crew.Value;
        ClearObstacles = Crew && clearObstacles.Value;
        ObstacleBreakSeconds = breakTime.BoundedValue;
        Creatures = Core && creatures.Value;
        Autopilot = Core && autopilot.Value;
    }

    internal static bool FollowingMesh(SteeringManager? steering) =>
        steering is IndoorsSteeringManager { CurrentPath: { Unreachable: false, Finished: false } path } &&
        Navigator.Routes.TryGetValue(path, out _);

    internal static bool UseMesh(Character? character) =>
        Core && (Creatures || character?.AIController is not EnemyAIController);

    internal static bool UseMesh(PathFinder finder)
    {
        if (!Core) { return false; }
        if (!Autopilot && finder.GetNodePenalty?.Target is Steering) { return false; }
        if (Creatures) { return true; }
        var manager = finder.GetSingleNodePenalty?.Target as IndoorsSteeringManager ??
            finder.GetNodePenalty?.Target as IndoorsSteeringManager;
        return UseMesh(manager?.character);
    }
}

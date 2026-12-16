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
        if (GameMain.NetworkMember.GameStarted && setting is not OrderScoreSetting) { return false; }
#if SERVER
        return client == null || client.Connection == GameMain.Server?.OwnerConnection ||
            client.HasPermission(ClientPermissions.ManageSettings);
#else
        return GameMain.Client?.IsServerOwner == true || client?.HasPermission(ClientPermissions.ManageSettings) == true;
#endif
    }

    private sealed class OrderScoreSetting : IntSetting
    {
        internal OrderScoreSetting() : base((SettingPrefix + "OrderScore").ToIdentifier(), 75, "Crew Order Score (-1 to 110)")
        {
            ShowInUI = true;
            Range = new(-1, 110);
            SyncMode = SettingSyncMode.ServerAuthority;
            IsAllowedToSet = CanEdit;
            ToolTip = "Enter -1 to use each order's own score, or 0 to 110 to override it. Scores above 100 outrank vanilla emergencies. Autonomous tasks win ties. Applies at the next task selection.";
        }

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
                if (!core.PendingValue) { NumberInput.Enabled = false; }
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
                if (!core.PendingValue) { TickBox.Enabled = false; }
            };
        }
#endif
    }

    private static readonly Feature core = new("NavMesh", "NavMesh Pathfinding",
        "Plan routes using the shape of rooms, passages and open water. Turn this off to use vanilla pathfinding and vanilla crew priorities.");
    private static readonly Feature environment = new("Environment", "Environmental Awareness",
        "Let crew weigh fire, flooding, water pressure and nearby threats when choosing routes and swimming positions. Turn this off to use vanilla fire, flooding and pressure penalties for routes.");
    private static readonly Feature avoidance = new("Avoidance", "Local Avoidance and Formation",
        "Let swimming crew and creatures steer around obstacles and each other, spread out when following and swim in formation.");
    private static readonly Feature crew = new("Crew", "Crew AI Improvements",
        "Improve outdoor tasks, reactor selection and repair positions. Stuck crew call for help and try ragdolling to get free.");
    private static readonly OrderScoreSetting orderScore = new();
    private static readonly Feature creatures = new("Creatures", "Creature Pathfinding",
        "Use NavMesh routes for creatures indoors and when roaming, pursuing targets or fleeing in open water.");
    private static readonly Feature autopilot = new("Autopilot", "Autopilot Pathfinding",
        "Plan autopilot routes and check turns using the size of the submarine and its docked vessels.");

    internal static void Register(ISettingsService service)
    {
        foreach (var setting in new ISetting[] { core, environment, avoidance, crew, orderScore, creatures, autopilot })
        { service.RegisterSetting(setting); }
        service.RegisterSetting(NavigationCompilation.JitWarmup);
    }

    // The vanilla graph is built in the finder constructor, before its owner assigns
    // the penalty callbacks. Keep construction and dispatch on the same settings.
    internal static bool Core { get; private set; } = true;
    internal static bool Environment { get; private set; } = true;
    internal static bool Avoidance { get; private set; } = true;
    internal static bool Crew { get; private set; } = true;
    internal static bool Creatures { get; private set; } = true;
    internal static bool Autopilot { get; private set; } = true;

    // IntSetting limits UI input but can also be loaded from XML or the network.
    internal static int OrderScore => Math.Clamp(orderScore.Value, orderScore.Range.X, orderScore.Range.Y);

    internal static void BeginRound()
    {
        Core = core.Value;
        Environment = Core && environment.Value;
        Avoidance = Core && avoidance.Value;
        Crew = Core && crew.Value;
        Creatures = Core && creatures.Value;
        Autopilot = Core && autopilot.Value;
    }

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

using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

public enum NavigationMark
{
    Walk, Swim, Crouch, Ladder, Stairs, Sea, Exterior, Terrain,
    Gap, Ascend, Drop, OneWay, Door, BreakDoor, Breach, Dock, Steer, Unknown
}

public enum NavigationLayer { Mesh, Connection, Route }

public readonly record struct NavigationSample(NavigationLayer Layer, NavigationMark Mark,
    Vector2 WorldPosition, Hull? Hull = null, ushort TargetId = 0, ushort InteractionId = 0,
    bool RequiresCrouch = false, bool OneWay = false)
{
    /// <summary>All mesh tags at the sampled height and waterline. Other layers use None.</summary>
    public NavTag Tags { get; init; }
}

/// <summary>Client-side marker. Matches runs on the game thread and should be cheap and side-effect free.</summary>
public interface INavigationMarker
{
    string Label { get; }
    Color Color { get; }
    bool Matches(in NavigationSample sample);
}

public static class NavigationMarkers
{
    internal readonly record struct Style(string Label, Color Color);
    private static readonly Style[] defaults =
    [
        new("Walk", new(60, 231, 186)), new("Swim", new(54, 171, 255)),
        new("Crouch", new(250, 103, 191)), new("Ladder", new(255, 218, 88)),
        new("Stairs", new(255, 142, 65)), new("Sea", new(58, 104, 204)),
        new("Exterior", new(49, 202, 217)), new("Terrain", new(175, 128, 245)),
        new("Gap", new(165, 255, 86)), new("Ascend", new(124, 255, 177)),
        new("Drop", new(255, 128, 99)), new("One-way", Color.White),
        new("Door", new(255, 190, 75)), new("Break door", new(255, 85, 85)),
        new("Breach", new(255, 112, 70)), new("Dock", new(194, 170, 255)),
        new("Steer", Color.DeepSkyBlue), new("Waypoint", Color.White)
    ];

    private sealed class Registration(INavigationMarker marker) : IDisposable
    {
        internal readonly INavigationMarker Marker = marker;
        public void Dispose()
        {
            if (rules.Remove(this)) { Invalidate(); }
        }
    }

    private static readonly List<Registration> rules = [];
    internal static int Revision { get; private set; }
    internal static bool HasRules => rules.Count != 0;
    internal static Style[] Legend { get; private set; } = defaults[..((int)NavigationMark.OneWay + 1)];

    /// <summary>Register on the game thread. Last registered wins. Dispose to unregister.</summary>
    public static IDisposable Register(INavigationMarker marker)
    {
        ArgumentNullException.ThrowIfNull(marker);
        ArgumentException.ThrowIfNullOrWhiteSpace(marker.Label);
        var token = new Registration(marker);
        rules.Add(token);
        try { Invalidate(); }
        catch { rules.Remove(token); throw; }
        return token;
    }

    /// <summary>Call after changing a rule or its presentation.</summary>
    public static void Invalidate()
    {
        Legend = [.. defaults[..((int)NavigationMark.OneWay + 1)],
            .. rules.Select(r => new Style(r.Marker.Label, r.Marker.Color))];
        Revision++;
    }

    internal static void Clear()
    {
        rules.Clear();
        Invalidate();
    }

    internal static Style Resolve(in NavigationSample sample)
    {
        for (int i = rules.Count - 1; i >= 0; i--)
        {
            var marker = rules[i].Marker;
            if (marker.Matches(in sample)) { return new(marker.Label, marker.Color); }
        }
        return defaults[(int)sample.Mark];
    }

    internal static NavigationMark MeshMark(NavTag tags, NavAction mode)
    {
        if ((tags & NavTag.Exterior) != 0) { return NavigationMark.Exterior; }
        if ((tags & NavTag.Terrain) != 0) { return NavigationMark.Terrain; }
        if ((tags & NavTag.Sea) != 0) { return NavigationMark.Sea; }
        if (mode == NavAction.Walk && (tags & NavTag.Stairs) != 0) { return NavigationMark.Stairs; }
        return Action(mode);
    }

    internal static NavigationMark Action(NavAction action) => action switch
    {
        NavAction.Walk => NavigationMark.Walk,
        NavAction.Swim => NavigationMark.Swim,
        NavAction.Climb => NavigationMark.Ladder,
        NavAction.Crouch => NavigationMark.Crouch,
        NavAction.Stairs => NavigationMark.Stairs,
        NavAction.Ascend => NavigationMark.Ascend,
        NavAction.Drop => NavigationMark.Drop,
        NavAction.Door => NavigationMark.Door,
        NavAction.BreakDoor => NavigationMark.BreakDoor,
        NavAction.Breach => NavigationMark.Breach,
        NavAction.Dock => NavigationMark.Dock,
        NavAction.Steer => NavigationMark.Steer,
        _ => NavigationMark.Unknown
    };
}

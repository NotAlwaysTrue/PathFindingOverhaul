using Barotrauma;
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

[NetworkSerialize]
internal readonly record struct LocalPacket(ushort Target, uint Generation, Vector2 Origin, byte[] Grid,
    Vector2[] Velocities, Vector2[] Slots, Vector2[] Obstacles, Vector2[] Feasible) : INetSerializableStruct;

internal static class LocalDiagnostics
{
    internal const int Columns = 15, Rows = 9, Step = 60;
    internal static Vector2 Offset(int i) => new((i % Columns - Columns / 2) * Step, (i / Columns - Rows / 2) * Step);

    internal static LocalPacket Capture(Selection selection, Character actor)
    {
        Vector2 origin = actor.WorldPosition;
        byte[] grid = [];
        if (NavigationSettings.Environment && actor.AIController is HumanAIController human)
        {
            var env = new EnvironmentEvaluator(human, observe:false);
            grid = new byte[Columns * Rows * 4];
            static byte Pack(float f) => (byte)Math.Clamp(MathF.Round(f * 8), 0, 255);
            for (int i = 0; i < Columns * Rows; i++)
            {
                Vector2 at = origin + Offset(i);
                if (Hull.FindHull(at, actor.CurrentHull) is not { } room) { continue; }
                var value = env.At(room, EnvironmentCostWorld.Read(room), at - room.WorldPosition);
                grid[4 * i] = Pack(value.Flooding); grid[4 * i + 1] = Pack(value.Combat);
                grid[4 * i + 2] = Pack(value.Fire); grid[4 * i + 3] = Pack(value.Pressure);
            }
        }
        Vector2[] velocities = [], slots = [], obstacles = [], polygon = [];
        if (AvoidanceWorld.Current(actor) is { } state && state.Next + 0.3 > Timing.TotalTime)
        {
            velocities = [state.Preferred, state.Result];
            obstacles = state.Bounds.Obstacles.Select(n => origin + n.Offset).ToArray();
            polygon = Feasible(state.Solver, state.Preferred.Length());
            if (FormationCoordinator.TryGet(actor, out var slot))
            { slots = FormationCoordinator.Candidates(slot).Take(15).Prepend(slot.Position).ToArray(); }
        }
        return new(selection.Target, selection.Generation, origin, grid, velocities, slots, obstacles, polygon);
    }

    private static Vector2[] Feasible(OrcaSolver solver, float speed)
    {
        var a = new List<Vector2>();
        var b = new List<Vector2>();
        for (int i = 0; i < 16; i++)
        {
            float angle = i * MathF.Tau / 16;
            a.Add(new Vector2(MathF.Cos(angle), MathF.Sin(angle)) * speed);
        }
        foreach (var line in solver.Lines)
        {
            if (a.Count == 0) { break; }
            b.Clear();
            var prev = a[^1];
            float first = MeshMath.Cross(line.Direction, prev - line.Point);
            foreach (var point in a)
            {
                float side = MeshMath.Cross(line.Direction, point - line.Point);
                if ((side >= 0) != (first >= 0)) { b.Add(Vector2.Lerp(prev, point, first / (first - side))); }
                if (side >= 0) { b.Add(point); }
                prev = point; first = side;
            }
            (a, b) = (b, a);
        }
        return a.Take(32).ToArray();
    }
}
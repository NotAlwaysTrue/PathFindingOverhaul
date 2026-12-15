using Barotrauma;
using Microsoft.Xna.Framework;
using Microsoft.Xna.Framework.Graphics;

namespace PathFindingOverhaul;

internal static partial class NavigationDisplay
{
    internal static LocalPacket? Local;
    internal static int Layer = 4;
    private static double nextSample;
    private static readonly Color[] colors = [Color.Blue, Color.MediumPurple, Color.OrangeRed, Color.DarkRed];
    private static readonly float[] scales = [3, 6, 12, 30];
    private static void DrawLocal(SpriteBatch batch, Camera cam, Selection selected)
    {
        if (Entity.FindEntityByID(selected.Target) is not Character actor || actor.IsDead) { return; }
        if (GameMain.Client == null && (Local == null || Timing.TotalTime >= nextSample))
        {
            nextSample = Timing.TotalTime + 0.2;
            Local = LocalDiagnostics.Capture(selected, actor);
        }
        if (Local is not { } data || data.Generation != selected.Generation || data.Target != selected.Target) { return; }
        var grid = data.Grid;
        var size = new Vector2(cam.Zoom * LocalDiagnostics.Step);
        for (int i = 0; Layer < 5 && i + 3 < grid.Length; i += 4)
        {
            float sum = (grid[i] + grid[i + 1] + grid[i + 2] + grid[i + 3]) / 8f;
            float f = Layer == 4 ? Math.Min(1, sum / 12) : grid[i + Layer] / (8 * scales[Layer]);
            if (f <= 0) { continue; }
            var color = Layer == 4 ? Color.Lerp(Color.LawnGreen, Color.Red, f) : colors[Layer];
            color.A = (byte)(45 + 90 * f);
            GUI.DrawRectangle(batch, cam.WorldToScreen(data.Origin + LocalDiagnostics.Offset(i / 4)) - size / 2, size, color, true);
        }
        Vector2 origin = cam.WorldToScreen(data.Origin);
        for (int i = data.Slots.Length - 1; i >= 0; i--)
        {
            GUI.DrawRectangle(batch, cam.WorldToScreen(data.Slots[i]) - new Vector2(5), new Vector2(10), Color.Cyan, i == 0);
        }
        foreach (var at in data.Obstacles) { GUI.DrawRectangle(batch, cam.WorldToScreen(at) - new Vector2(6), new Vector2(12), Color.Yellow, false, thickness: 2); }
        Vector2 Velocity(Vector2 v) => cam.WorldToScreen(data.Origin + v * 0.35f);
        for (int i = 0; i < data.Feasible.Length; i++)
        { GUI.DrawLine(batch, Velocity(data.Feasible[i]), Velocity(data.Feasible[(i + 1) % data.Feasible.Length]), Color.LightGreen); }
        if (data.Velocities.Length == 2)
        {
            GUI.DrawLine(batch, origin, Velocity(data.Velocities[0]), Color.White, width: 4);
            GUI.DrawLine(batch, origin, Velocity(data.Velocities[1]), Color.LimeGreen, width: 2);
        }
    }
}
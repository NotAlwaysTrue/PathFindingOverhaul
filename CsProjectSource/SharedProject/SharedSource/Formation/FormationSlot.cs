using Microsoft.Xna.Framework;
namespace PathFindingRework;

internal readonly record struct FormationSlot(FormationGroup Key, int Index, Vector2 Position, float Approach,
    double PursuitUntil = 0);
internal enum FormationKind : byte { Swarm, Pursuit, Follow }

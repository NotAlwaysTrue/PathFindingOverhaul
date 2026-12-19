# PathFindingOverhaul

[Navigation API](Docs/NavMeshQuery.md) · [Reference assemblies](NuGet/README.md)

## Using another crew AI

Keep **NavMesh Pathfinding** on and turn **Crew AI Improvements** off before starting the next round. In multiplayer, change this setting in the lobby. PFO follows the destinations and movement restrictions supplied by the game or other mods. It still plans routes and guides movement along them, including ladders, platforms and obstacle avoidance.

The game or other mods control order priorities, task selection, arrival checks, following and repairs. PFO skips crew formations, stuck recovery and obstacle breaking. Your **Crew Order Score** is saved and applies again when you re-enable crew improvements.

## License

Original code and documentation are available under the [MIT License](https://github.com/NotAlwaysTrue/PathFindingOverhaul/blob/main/LICENSE). Third-party code and game assets remain subject to their own terms.

OrcaSolver.cs adapts RVO2-CS under Apache-2.0. The runtime mod ships Clipper2 under BSL-1.0 (Boost Software License). See the [third-party licenses](https://github.com/NotAlwaysTrue/PathFindingOverhaul/tree/main/Content).

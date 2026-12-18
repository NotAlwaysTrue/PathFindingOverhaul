/*
 * Agent.cs
 * RVO2 Library C#
 *
 * SPDX-FileCopyrightText: 2008 University of North Carolina at Chapel Hill
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Please send all bug reports to <geom@cs.unc.edu>.
 *
 * The authors may be contacted via:
 *
 * Jur van den Berg, Stephen J. Guy, Jamie Snape, Ming C. Lin, Dinesh Manocha
 * Dept. of Computer Science
 * 201 S. Columbia St.
 * Frederick P. Brooks, Jr. Computer Science Bldg.
 * Chapel Hill, N.C. 27599-3175
 * United States of America
 *
 * <http://gamma.cs.unc.edu/RVO2/>
 */
// Adapted from snape/RVO2-CS acf15bacd4b8fafaf5bcfd71b7c418627770f3ec.
// XNA vectors, caller-supplied relative state, asymmetric responsibility and reusable buffers.
// See Content/RVO2-CS-LICENSE.txt.
using Microsoft.Xna.Framework;

namespace PathFindingOverhaul;

internal sealed class OrcaSolver
{
    internal struct Line { internal Vector2 Point, Direction; }
    internal readonly List<Line> Lines = new(16);
    private readonly List<Line> projLines = new(16);
    private static float Det(Vector2 a, Vector2 b) => a.X * b.Y - a.Y * b.X;

    internal bool Feasible(Vector2 velocity, int hard)
    {
        if (!float.IsFinite(velocity.LengthSquared())) { return false; }
        for (int i = 0; i < hard; i++)
        {
            if (Det(Lines[i].Direction, Lines[i].Point - velocity) > 0.001f) { return false; }
        }
        return true;
    }

    internal Vector2 Solve(Vector2 preferred, float speed, int hard = 0)
    {
        int fail = LinearProgram2(Lines, speed, preferred, false, out var result);
        if (fail < Lines.Count) { LinearProgram3(Lines, hard, fail, speed, ref result); }
        // LP3 may intersect nearly parallel constraints far outside the speed disk.
        // Enforce the native movement cap even after single-precision rounding.
        float length = result.Length();
        if (!float.IsFinite(length)) { return Vector2.Zero; }
        return length > speed ? result * (speed / length) : result;
    }

    internal void Add(Vector2 relativePosition, Vector2 relativeVelocity, Vector2 velocity,
        float combinedRadius, float horizon, float step, float responsibility, bool first)
    {
        float invTimeHorizon = 1 / horizon;
        float distSq = relativePosition.LengthSquared();
        float combinedRadiusSq = combinedRadius * combinedRadius;

        Line line;
        Vector2 u;

        if (distSq > combinedRadiusSq)
        {
            /* No collision. */
            Vector2 w = relativeVelocity - invTimeHorizon * relativePosition;

            /* Vector from cutoff center to relative velocity. */
            float wLengthSq = w.LengthSquared();
            float dotProduct1 = Vector2.Dot(w, relativePosition);

            if (dotProduct1 < 0.0f && dotProduct1 * dotProduct1 > combinedRadiusSq * wLengthSq)
            {
                /* Project on cut-off circle. */
                float wLength = MathF.Sqrt(wLengthSq);
                Vector2 unitW = w / wLength;

                line.Direction = new Vector2(unitW.Y, -unitW.X);
                u = (combinedRadius * invTimeHorizon - wLength) * unitW;
            }
            else
            {
                /* Project on legs. */
                float leg = MathF.Sqrt(distSq - combinedRadiusSq);

                if (Det(relativePosition, w) > 0.0f)
                {
                    /* Project on left leg. */
                    line.Direction = new Vector2(relativePosition.X * leg - relativePosition.Y * combinedRadius, relativePosition.X * combinedRadius + relativePosition.Y * leg) / distSq;
                }
                else
                {
                    /* Project on right leg. */
                    line.Direction = -new Vector2(relativePosition.X * leg + relativePosition.Y * combinedRadius, -relativePosition.X * combinedRadius + relativePosition.Y * leg) / distSq;
                }

                float dotProduct2 = Vector2.Dot(relativeVelocity, line.Direction);
                u = dotProduct2 * line.Direction - relativeVelocity;
            }
        }
        else
        {
            /* Collision. Project on cut-off circle of time timeStep. */
            float invTimeStep = 1.0f / step;

            /* Vector from cutoff center to relative velocity. */
            Vector2 w = relativeVelocity - invTimeStep * relativePosition;

            float wLength = w.Length();
            Vector2 unitW;

            if (wLength == 0.0f)
            {
                if (combinedRadius == 0.0f)
                {
                    return;
                }

                /* At the cut-off center, use opposing directions. */
                unitW = distSq > 0.0f
                    ? -relativePosition / MathF.Sqrt(distSq)
                    : new Vector2(first ? -1.0f : 1.0f, 0.0f);
            }
            else
            {
                unitW = w / wLength;
            }

            line.Direction = new Vector2(unitW.Y, -unitW.X);
            u = (combinedRadius * invTimeStep - wLength) * unitW;
        }

        line.Point = velocity + responsibility * u;
        Lines.Add(line);
    }

    private bool LinearProgram1(List<Line> lines, int lineNo, float radius, Vector2 optVelocity, bool directionOpt, ref Vector2 result)
    {
        // Anchor the line at its nearest point to zero before intersecting the disk.
        var lineAtOrigin = lines[lineNo];
        Vector2 axis = new(-lineAtOrigin.Direction.Y, lineAtOrigin.Direction.X);
        lineAtOrigin.Point = Vector2.Dot(axis, lineAtOrigin.Point) * axis;
        lines[lineNo] = lineAtOrigin;
        float discriminant = radius * radius - lineAtOrigin.Point.LengthSquared();

        if (discriminant < 0.0f)
        {
            /* Max speed circle fully invalidates line lineNo. */
            return false;
        }

        float sqrtDiscriminant = MathF.Sqrt(discriminant);
        float tLeft = -sqrtDiscriminant;
        float tRight = sqrtDiscriminant;

        for (int i = 0; i < lineNo; ++i)
        {
            float denominator = Det(lines[lineNo].Direction, lines[i].Direction);
            float numerator = Det(lines[i].Direction, lines[lineNo].Point - lines[i].Point);

            if (MathF.Abs(denominator) <= 1e-5f)
            {
                /* Lines lineNo and i are (almost) parallel. */
                if (numerator < 0.0f)
                {
                    return false;
                }

                continue;
            }

            float t = numerator / denominator;

            if (denominator >= 0.0f)
            {
                /* Line i bounds line lineNo on the right. */
                tRight = Math.Min(tRight, t);
            }
            else
            {
                /* Line i bounds line lineNo on the left. */
                tLeft = Math.Max(tLeft, t);
            }

            if (tLeft > tRight)
            {
                return false;
            }
        }

        if (directionOpt)
        {
            /* Optimize direction. */
            if (Vector2.Dot(optVelocity, lines[lineNo].Direction) > 0.0f)
            {
                /* Take right extreme. */
                result = lines[lineNo].Point + tRight * lines[lineNo].Direction;
            }
            else
            {
                /* Take left extreme. */
                result = lines[lineNo].Point + tLeft * lines[lineNo].Direction;
            }
        }
        else
        {
            /* Optimize closest point. */
            float t = Vector2.Dot(lines[lineNo].Direction, optVelocity - lines[lineNo].Point);

            if (t < tLeft)
            {
                result = lines[lineNo].Point + tLeft * lines[lineNo].Direction;
            }
            else if (t > tRight)
            {
                result = lines[lineNo].Point + tRight * lines[lineNo].Direction;
            }
            else
            {
                result = lines[lineNo].Point + t * lines[lineNo].Direction;
            }
        }

        return true;
    }

    /// <summary>Solves a two-dimensional linear program subject to linear
    /// constraints defined by lines and a circular constraint.</summary>
    ///
    /// <returns>The number of the line it fails on, and the number of lines
    /// if successful.</returns>
    ///
    /// <param name="lines">Lines defining the linear constraints.</param>
    /// <param name="radius">The radius of the circular constraint.</param>
    /// <param name="optVelocity">The optimization velocity.</param>
    /// <param name="directionOpt">True if the direction should be optimized.
    /// </param>
    /// <param name="result">A reference to the result of the linear program.
    /// </param>
    private int LinearProgram2(List<Line> lines, float radius, Vector2 optVelocity, bool directionOpt, out Vector2 result)
    {
        if (directionOpt)
        {
            /*
             * Optimize direction. Note that the optimization velocity is of
             * unit length in this case.
             */
            result = optVelocity * radius;
        }
        else if (optVelocity.LengthSquared() > radius * radius)
        {
            /* Optimize closest point and outside circle. */
            result = Vector2.Normalize(optVelocity) * radius;
        }
        else
        {
            /* Optimize closest point and inside circle. */
            result = optVelocity;
        }

        for (int i = 0; i < lines.Count; ++i)
        {
            if (Det(lines[i].Direction, lines[i].Point - result) > 0.0f)
            {
                /* Result does not satisfy constraint i. Compute new optimal result. */
                Vector2 tempResult = result;
                if (!LinearProgram1(lines, i, radius, optVelocity, directionOpt, ref result))
                {
                    result = tempResult;

                    return i;
                }
            }
        }

        return lines.Count;
    }

    /// <summary>Solves a two-dimensional linear program subject to linear
    /// constraints defined by lines and a circular constraint.</summary>
    ///
    /// <param name="lines">Lines defining the linear constraints.</param>
    /// <param name="numObstLines">Count of obstacle lines.</param>
    /// <param name="beginLine">The line on which the 2-d linear program
    /// failed.</param>
    /// <param name="radius">The radius of the circular constraint.</param>
    /// <param name="result">A reference to the result of the linear program.
    /// </param>
    private void LinearProgram3(List<Line> lines, int numObstLines, int beginLine, float radius, ref Vector2 result)
    {
        float distance = 0.0f;

        for (int i = beginLine; i < lines.Count; ++i)
        {
            if (Det(lines[i].Direction, lines[i].Point - result) > distance)
            {
                /* Result does not satisfy constraint of line i. */
                projLines.Clear();
                for (int ii = 0; ii < numObstLines; ++ii)
                {
                    projLines.Add(lines[ii]);
                }

                for (int j = numObstLines; j < i; ++j)
                {
                    Line line;

                    float determinant = Det(lines[i].Direction, lines[j].Direction);

                    if (MathF.Abs(determinant) <= 1e-5f)
                    {
                        /* Line i and line j are parallel. */
                        if (Vector2.Dot(lines[i].Direction, lines[j].Direction) > 0.0f)
                        {
                            /* Line i and line j point in the same direction. */
                            continue;
                        }
                        else
                        {
                            /* Line i and line j point in opposite direction. */
                            line.Point = 0.5f * (lines[i].Point + lines[j].Point);
                        }
                    }
                    else
                    {
                        line.Point = lines[i].Point + (Det(lines[j].Direction, lines[i].Point - lines[j].Point) / determinant) * lines[i].Direction;
                    }

                    line.Direction = Vector2.Normalize(lines[j].Direction - lines[i].Direction);
                    projLines.Add(line);
                }

                Vector2 tempResult = result;
                if (LinearProgram2(projLines, radius, new Vector2(-lines[i].Direction.Y, lines[i].Direction.X), true, out result) < projLines.Count)
                {
                    /*
                     * This should in principle not happen. The result is by
                     * definition already in the feasible region of this
                     * linear program. If it fails, it is due to small
                     * floating point error, and the current result is kept.
                     */
                    result = tempResult;
                }

                distance = Det(lines[i].Direction, lines[i].Point - result);
            }
        }
    }
}
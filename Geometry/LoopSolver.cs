using System.Collections.Generic;
using Unity.Mathematics;

namespace NetworkMultitool.Geometry
{
    /// <summary>One arc tangent to both guide rays, either inside their corner (direct) or as a loop around it; port of CS1 BaseCreateLoopMode and MiddleCircle.</summary>
    public sealed class LoopSolver
    {
        private readonly Point start;
        private readonly Point end;
        private readonly float minPossibleRadius;
        private readonly float maxPossibleRadius;
        private readonly float height;
        private readonly bool intersects;
        private readonly float startT;
        private readonly float endT;
        private readonly float guideAngle;
        private readonly float3 centerLinePos;
        private readonly float3 centerLineDir;
        private readonly bool parallel;
        private readonly float halfGap;
        private readonly float3 uTurnCenter;
        private readonly float3 uTurnSide;

        private float radius;
        private float advance;
        private float minInsideRadius;
        private float maxInsideRadius;
        private float minOutsideRadius;
        private float maxOutsideRadius;

        /// <summary>Directions point into the connection from each attach node.</summary>
        public LoopSolver(Point start, Point end, float minRadius, float maxRadius)
        {
            this.start = start;
            this.end = end;
            minPossibleRadius = minRadius;
            maxPossibleRadius = maxRadius;
            height = (start.Position.y + end.Position.y) / 2f;

            intersects = Vec.IntersectXZ(start.Position, start.Direction, end.Position, end.Direction, out startT, out endT) && math.abs(startT) <= 5000f && math.abs(endT) <= 5000f;
            guideAngle = Vec.Angle(start.Direction, end.Direction);
            centerLinePos = Vec.WithY((start.Position + start.Direction * startT + end.Position + end.Direction * endT) / 2f, height);
            centerLineDir = Vec.NormalizeXZ(start.Direction + end.Direction);

            // Guides heading the same way without a usable crossing: a half turn as wide as the gap, level with the node further ahead.
            // shortcut: guides crossing beyond 5 km are treated as parallel, leaving a kink of half their angle at each end; solve them exactly if that shows.
            if (!intersects && Vec.DotXZ(start.Direction, end.Direction) > 0f)
            {
                var gap = Vec.Flat(end.Position - start.Position);
                var along = Vec.DotXZ(gap, centerLineDir);
                var lateral = gap - centerLineDir * along;
                halfGap = math.length(lateral) / 2f;
                parallel = halfGap > 0.5f;
                if (parallel)
                {
                    uTurnSide = lateral / (2f * halfGap);
                    uTurnCenter = Vec.WithY(start.Position + centerLineDir * math.max(along, 0f) + lateral / 2f, height);
                }
            }

            CalculateLimits();
            // The largest direct circle (or smallest loop) leaves no straight at the nearer end; CS1 started at 50 m, which near-parallel guides push kilometres away.
            radius = parallel ? halfGap : PossibleDirect ? maxInsideRadius : minOutsideRadius;
        }

        public Arc Arc { get; } = new Arc();
        public Straight StartStraight { get; private set; }
        public Straight EndStraight { get; private set; }

        public bool PossibleDirect => startT >= 0f && endT >= 0f;
        public bool ForceLoop { get; set; }
        public bool IsDirect => PossibleDirect && !ForceLoop;

        public float MinRadius => parallel ? halfGap : IsDirect ? minInsideRadius : minOutsideRadius;
        public float MaxRadius => parallel ? halfGap : IsDirect ? maxInsideRadius : maxOutsideRadius;

        public float Radius
        {
            get => radius;
            set => radius = math.clamp(value, MinRadius, MaxRadius);
        }

        /// <summary>How far a half turn between parallel guides sits beyond the node further ahead, adding a straight on both sides.</summary>
        public float Advance
        {
            get => advance;
            set => advance = math.max(value, 0f);
        }

        private float HalfAbsGuideAngle => math.abs(guideAngle) / 2f;
        private Turn Turn => IsDirect == guideAngle >= 0f ? Turn.Right : Turn.Left;

        /// <summary>Port of the MiddleCircle.CenterPos setter: derives the radius (and possibly the loop mode) from a dragged center.</summary>
        public void SetCenter(float3 position)
        {
            if (parallel)
            {
                Advance = Vec.DotXZ(position - uTurnCenter, centerLineDir);
                return;
            }

            if (!intersects)
                return;

            var normal = Vec.Turn90(centerLineDir, true);
            if (!Vec.IntersectXZ(centerLinePos, centerLineDir, position, normal, out var t, out _))
                return;

            var newRadius = t * math.sin(HalfAbsGuideAngle);
            if (PossibleDirect)
            {
                // The side of the corner picks the mode (Solve puts a direct center at -distant). CS1 toggled it below the minimum radius, which flipped every frame near the corner.
                ForceLoop = t > 0f;
                Radius = math.abs(newRadius);
            }
            else
                Radius = math.max(newRadius, 0f);
        }

        /// <summary>Sets the radius so the circle passes through a dragged edge position, keeping the direct/loop choice.</summary>
        public void SetEdge(float3 position)
        {

            if (!intersects)
                return;

            var sin = math.sin(HalfAbsGuideAngle);
            var cos2 = 1f - sin * sin;
            if (cos2 < 1e-6f)
                return;

            // The center is at s along the center line and the radius is |s| * sin: solve |q - dir * s| = |s| * sin for s.
            var q = Vec.Flat(position - centerLinePos);
            var along = Vec.DotXZ(q, centerLineDir);
            var disc = along * along - cos2 * math.lengthsq(q);
            if (disc < 0f)
                return;

            var root = math.sqrt(disc);
            var sign = IsDirect ? -1f : 1f;
            var current = radius / sin;
            var near = sign * (along - root) / cos2;
            var far = sign * (along + root) / cos2;
            if (near <= 0f || (far > 0f && math.abs(far - current) < math.abs(near - current)))
                near = far;
            if (near > 0f)
                Radius = near * sin;
        }

        public SolveResult Solve(float maxSegmentLength, List<Point> points)
        {
            points.Clear();
            if (!intersects && !parallel)
                return SolveResult.NotIntersect;

            CalculateLimits();
            Radius = radius;
            Arc.Height = height;
            Arc.Radius = radius;

            if (parallel)
            {
                // The radius is set by the gap: only the network's minimum can refuse it.
                Arc.MinRadius = minPossibleRadius;
                Arc.MaxRadius = float.MaxValue;
                Arc.Center = uTurnCenter + centerLineDir * advance;
                Arc.StartRadiusDir = -uTurnSide;
                Arc.EndRadiusDir = uTurnSide;
                Arc.Turn = Vec.DotXZ(Vec.Turn90(-uTurnSide, true), centerLineDir) > 0f ? Turn.Right : Turn.Left;
            }
            else
            {
                var turn = Turn;
                var distant = radius / math.sin(HalfAbsGuideAngle);
                Arc.Turn = turn;
                Arc.MinRadius = MinRadius;
                Arc.MaxRadius = MaxRadius;
                Arc.Center = centerLinePos + centerLineDir * (IsDirect ? -distant : distant);
                Arc.StartRadiusDir = Vec.Turn90(start.Direction, turn == Turn.Left);
                Arc.EndRadiusDir = Vec.Turn90(end.Direction, turn == Turn.Right);
            }

            var startPos = Vec.WithY(start.Position, height);
            var endPos = Vec.WithY(end.Position, height);
            StartStraight = new Straight(startPos, Arc.StartPos);
            EndStraight = new Straight(Arc.EndPos, endPos);

            if (!Arc.IsCorrect)
                return SolveResult.WrongShape;

            points.Add(new Point(startPos, start.Direction));
            if (!StartStraight.IsShort)
                points.AddRange(StartStraight.Parts(maxSegmentLength));
            points.AddRange(Arc.GetParts(StartStraight, EndStraight, maxSegmentLength));
            if (!EndStraight.IsShort)
                points.AddRange(EndStraight.Parts(maxSegmentLength));
            points.Add(new Point(endPos, -end.Direction));
            return SolveResult.Ok;
        }

        // Port of MiddleCircle.Calculate.
        private void CalculateLimits()
        {
            var tan = math.tan(HalfAbsGuideAngle);
            minInsideRadius = minPossibleRadius;
            maxInsideRadius = tan * math.min(startT, endT);
            minOutsideRadius = math.max(tan * math.max(-math.min(startT, 0f), -math.min(endT, 0f)), minPossibleRadius);
            // Below the minimum when the guides are nearly opposite: the shape is then refused (CS1 allowed min + 200, a circle of tens of km).
            maxOutsideRadius = maxPossibleRadius;
        }
    }
}

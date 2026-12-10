using System.Collections.Generic;
using NetworkMultitool.Geometry;
using NetworkMultitool.Tool;
using Unity.Entities;
using Unity.Mathematics;
using static NetworkMultitool.Localization.Texts;

namespace NetworkMultitool.Modes
{
    /// <summary>Connects two segments with a single arc, direct or looping (port of CS1 CreateLoopMode).</summary>
    public sealed class LoopMode : CreateModeBase
    {
        private LoopSolver _solver;
        private Point _start;
        private Point _end;
        private float _width;
        private Entity _startNode;
        private Entity _endNode;

        public override ToolModeId Id => ToolModeId.Loop;

        protected override string ExtraHints =>
            Hint(DragMouse, "LoopHintDrag") + Hint("Shift+" + DragMouse, "HintSnap") + Hint(KeyNames.Of(ToolAction.RadiusUp, ToolAction.RadiusDown), "HintRadius") + Hint(KeyNames.Of(ToolAction.Side), "LoopHintSide");

        protected override SolveResult Solve(ToolContext ctx, List<Point> points)
        {
            if (_solver == null || !_start.Equals(StartPoint) || !_end.Equals(EndPoint) || _width != NewWidth(ctx))
            {
                // Settings carry over a shift or a type change, not other ends: a radius or loop choice from another pair can throw the circle kilometres away.
                var old = FirstNode == _startNode && SecondNode == _endNode ? _solver : null;
                _startNode = FirstNode;
                _endNode = SecondNode;
                _start = StartPoint;
                _end = EndPoint;
                _width = NewWidth(ctx);
                _solver = new LoopSolver(StartPoint, EndPoint, _width, 5000f);
                if (old != null)
                {
                    // ForceLoop first: the radius clamp depends on it.
                    _solver.ForceLoop = old.ForceLoop;
                    _solver.Radius = old.Radius;
                    _solver.Advance = old.Advance;
                }
            }

            return _solver.Solve(ctx.MaxSegmentLength, points);
        }

        protected override bool ConsumeClick(ToolContext ctx)
        {
            Dragging = Grab(ctx);
            return Dragging != Drag.None;
        }

        // A circle reaching out of the map stays draggable so it can be fixed.
        private bool HasShape => _solver != null && Second != Entity.Null && (Result == SolveResult.Ok || Result == SolveResult.OutOfMap);

        /// <summary>What a click at the cursor would grab.</summary>
        private Drag Grab(ToolContext ctx)
        {
            if (!HasShape || !ctx.HasHit)
                return Drag.None;
            var distance = math.distance(Vec.Flat(ctx.MousePosition), Vec.Flat(_solver.Arc.Center));
            if (distance < GrabDistance)
                return Drag.Center;
            // The circle touches both guides near their nodes: a click on an end node keeps changing the direction.
            return !HoverEnd && math.abs(distance - _solver.Arc.Radius) < GrabDistance ? Drag.Edge : Drag.None;
        }

        protected override void OnKeys(ToolContext ctx)
        {
            if (_solver == null || Second == Entity.Null)
                return;

            if (ctx.Pressed(ToolAction.RadiusUp))
            {
                _solver.Radius += 10f * ctx.StepMultiplier;
                MarkDirty();
            }

            if (ctx.Pressed(ToolAction.RadiusDown))
            {
                _solver.Radius -= 10f * ctx.StepMultiplier;
                MarkDirty();
            }

            if (ctx.Pressed(ToolAction.Side))
            {
                _solver.ForceLoop = !_solver.ForceLoop;
                MarkDirty();
            }
        }

        protected override void OnDrag(ToolContext ctx)
        {
            if (Dragging == Drag.Center)
                _solver.SetCenter(ctx.MousePosition);
            else
                _solver.SetEdge(ctx.MousePosition);
            _solver.Radius = ctx.Snap(_solver.Radius);
            _solver.Advance = ctx.Snap(_solver.Advance);
        }

        protected override void RenderShape(ToolContext ctx, Overlay overlay)
        {
            if (!HasShape)
                return;
            DrawHandles(ctx, overlay, _solver.Arc, Overlay.Gray, Dragging != Drag.None ? Dragging : Grab(ctx));
        }

        protected override void OnReset() => _solver = null;
    }
}

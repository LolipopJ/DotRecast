using System.Linq;
using DotRecast.Core;
using NUnit.Framework;

namespace DotRecast.Recast.Test;

public class VNavContourTest
{
    [Test]
    public void SharedEdge_RetainsVerticalPeakOnBothSides()
    {
        var field = new RcCompactHeightfield
        {
            width = 5, height = 2, spanCount = 10, maxRegions = 2, cs = 1, ch = 1,
            cells = new RcCompactCell[10], spans = new RcCompactSpan[10],
            areas = Enumerable.Repeat(1, 10).ToArray()
        };
        for (int i = 0; i < field.spanCount; ++i)
        {
            int x = i % field.width, z = i / field.width;
            field.cells[i] = new RcCompactCell(i, 1);
            var span = RcCompactSpanBuilder.NewBuilder();
            span.y = x == 2 ? 4 : 0;
            span.reg = z + 1;
            span.h = 8;
            for (int dir = 0; dir < 4; ++dir)
            {
                int nx = x + RcRecast.GetDirOffsetX(dir);
                int nz = z + RcRecast.GetDirOffsetY(dir);
                bool inside = nx >= 0 && nx < field.width && nz >= 0 && nz < field.height;
                RcRecast.SetCon(span, dir, inside ? 0 : RcRecast.RC_NOT_CONNECTED);
            }
            field.spans[i] = span.Build();
        }

        var contours = RcContours.BuildContours(new RcContext(), field, 0.5f, 0, 0, preserveHeight: true);
        Assert.That(contours.conts, Has.Count.EqualTo(2));

        static (int X, int Y, int Z)[] Edge(RcContour contour) =>
            Enumerable.Range(0, contour.nverts)
                .Select(i => (X: contour.verts[4 * i], Y: contour.verts[4 * i + 1], Z: contour.verts[4 * i + 2]))
                .Where(v => v.Z == 1).OrderBy(v => v.X).ToArray();

        var edgeA = Edge(contours.conts[0]);
        var edgeB = Edge(contours.conts[1]);
        Assert.That(edgeA.Max(v => v.Y), Is.EqualTo(4));
        Assert.That(edgeB, Is.EqualTo(edgeA));
    }
}

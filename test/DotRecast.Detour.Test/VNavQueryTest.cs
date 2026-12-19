using System.Collections.Generic;
using DotRecast.Core.Numerics;
using NUnit.Framework;
using static DotRecast.Detour.DtDetour;

namespace DotRecast.Detour.Test;

public class VNavQueryTest
{
    private sealed class Query(DtNavMesh navmesh) : DtNavMeshQuery(navmesh)
    {
        public DtStatus Portal(long from, long to, out RcVec3f left, out RcVec3f right)
            => GetPortalPoints(from, to, out left, out right, out _, out _);
    }

    private static DtNavMesh CreateMesh(bool withPoints = false)
    {
        var navmesh = new DtNavMesh();
        var param = new DtNavMeshParams { tileWidth = 3, tileHeight = 1, maxTiles = 1, maxPolys = 8 };
        Assert.That(navmesh.Init(param, 4).Succeeded(), Is.True);

        var polys = new DtPoly[withPoints ? 5 : 3];
        var verts = new List<float>();
        for (int x = 0; x <= 3; ++x)
            verts.AddRange([x, 0, 0, x, 0, 1]);

        for (int i = 0; i < 3; ++i)
        {
            var poly = polys[i] = new DtPoly(i, 4) { flags = 1, vertCount = 4 };
            poly.verts[0] = i * 2;
            poly.verts[1] = i * 2 + 1;
            poly.verts[2] = i * 2 + 3;
            poly.verts[3] = i * 2 + 2;
            poly.neis[0] = i;
            poly.neis[2] = i < 2 ? i + 2 : 0;
        }

        if (withPoints)
        {
            for (int i = 3; i < 5; ++i)
            {
                var point = polys[i] = new DtPoly(i, 4) { flags = 1, vertCount = 1, firstLink = DT_NULL_LINK };
                point.SetPolyType(DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION);
                point.verts[0] = verts.Count / 3;
                verts.AddRange([i == 3 ? 0.5f : 2.5f, 0, 0.5f]);
            }
        }

        var data = new DtMeshData
        {
            header = new DtMeshHeader { polyCount = polys.Length, vertCount = verts.Count / 3, maxLinkCount = 6 },
            polys = polys,
            verts = verts.ToArray()
        };
        Assert.That(navmesh.AddTile(data, 0, 0, out long a).Succeeded(), Is.True);
        if (withPoints)
        {
            var tile = navmesh.GetTile(0);
            navmesh.AddLink(tile, polys[0], a | 3, 0xff, 0xff);
            navmesh.AddLink(tile, polys[3], a, 0, 0xff);
            navmesh.AddLink(tile, polys[2], a | 4, 0xff, 0xff);
            navmesh.AddLink(tile, polys[4], a | 2, 0, 0xff);
            navmesh.AddLink(tile, polys[3], a | 4, 0, 0);
        }
        return navmesh;
    }

    [Test]
    public void AddLink_GrowsWithoutJoiningFreeList()
    {
        var navmesh = CreateMesh(withPoints: true);
        var tile = navmesh.GetTile(0);
        long a = navmesh.GetPolyRefBase(tile);
        long b = a | 1, c = a | 2, p = a | 3, q = a | 4;
        Assert.That(tile.links.Length, Is.GreaterThanOrEqualTo(9));
        Assert.That(tile.data.header.maxLinkCount, Is.EqualTo(6));

        var visited = new HashSet<int>();
        void CheckLinks(int poly, params long[] targets)
        {
            int index = tile.data.polys[poly].firstLink;
            foreach (long target in targets)
            {
                Assert.That(index, Is.Not.EqualTo(DT_NULL_LINK));
                Assert.That(visited.Add(index), Is.True);
                Assert.That(tile.links[index].refs, Is.EqualTo(target));
                index = tile.links[index].next;
            }
            Assert.That(index, Is.EqualTo(DT_NULL_LINK));
        }

        CheckLinks(0, p, b);
        CheckLinks(1, a, c);
        CheckLinks(2, q, b);
        CheckLinks(3, q, a);
        CheckLinks(4, c);
        for (int i = tile.linksFreeList; i != DT_NULL_LINK; i = tile.links[i].next)
            Assert.That(visited.Add(i), Is.True);
        Assert.That(visited, Has.Count.EqualTo(tile.links.Length));
    }

    [Test]
    public void Portal_TwoPointPolysUsesDestination()
    {
        var navmesh = CreateMesh(withPoints: true);
        long a = navmesh.GetPolyRefBase(navmesh.GetTile(0));
        long p = a | 3, q = a | 4;
        var query = new Query(navmesh);
        var status = query.Portal(p, q, out var left, out var right);
        var reverseStatus = query.Portal(q, p, out _, out _);
        Assert.That(status.Succeeded(), Is.True);
        Assert.That(left, Is.EqualTo(navmesh.GetPolyCenter(q)));
        Assert.That(right, Is.EqualTo(left));
        Assert.That(reverseStatus.Failed(), Is.True);
    }
}

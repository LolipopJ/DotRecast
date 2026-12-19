using System.Collections.Generic;
using DotRecast.Core.Numerics;
using NUnit.Framework;
using static DotRecast.Detour.DtDetour;

namespace DotRecast.Detour.Test;

public class VNavQueryTest
{
    private sealed class Query(DtNavMesh navmesh) : DtNavMeshQuery(navmesh)
    {
        public int Flags(long id) => m_nodePool.FindNode(id).flags;

        public DtStatus Portal(long from, long to, out RcVec3f left, out RcVec3f right)
            => GetPortalPoints(from, to, out left, out right, out _, out _);
    }

    private static DtNavMesh CreateMesh(bool withPoints = false, int capacity = 6)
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
                var point = polys[i] = new DtPoly(i, 1) { flags = 1, vertCount = 1, firstLink = DT_NULL_LINK };
                point.SetPolyType(DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION);
                point.verts[0] = verts.Count / 3;
                verts.AddRange([i == 3 ? 0.5f : 2.5f, 0, 0.5f]);
            }
        }

        var data = new DtMeshData
        {
            header = new DtMeshHeader { polyCount = polys.Length, vertCount = verts.Count / 3, maxLinkCount = capacity },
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
    public void AddTile_GrowsLinksForBuiltInAdjacency()
    {
        var mesh = CreateMesh(capacity: 2);
        var tile = mesh.GetTile(0);
        long a = mesh.GetPolyRefBase(tile);
        var query = new Query(mesh);
        Assert.That(query.Portal(a | 1, a | 2, out _, out _).Succeeded(), Is.True);
        Assert.That(query.Portal(a | 2, a | 1, out _, out _).Succeeded(), Is.True);
        Assert.That(tile.data.header.maxLinkCount, Is.EqualTo(2));
    }

    [Test]
    public void FinalizeShortcut_RejectsEndpointOutsideNarrowedPortal()
    {
        var mesh = CreateMesh();
        var tile = mesh.GetTile(0);
        long a = mesh.GetPolyRefBase(tile);
        var query = new Query(mesh);
        query.InitSlicedFindPath(a, a | 2, Start, End, new DtQueryDefaultFilter(), DtFindPathOption.AnyAngle);
        Assert.That(query.UpdateSlicedFindPath(8, out _).Succeeded(), Is.True);
        Assert.That(query.Flags(a | 2) & DtNodeFlags.DT_NODE_PARENT_DETACHED, Is.Not.Zero);

        // Keep B and C adjacent but exclude the shortcut endpoint at z=0.5.
        var link = tile.links[tile.links[tile.data.polys[1].firstLink].next];
        Assert.That(link.refs, Is.EqualTo(a | 2));
        link.side = 0;
        link.bmax = 64;
        var status = query.FinalizeSlicedFindPath(new long[3], out _, 3);
        Assert.That(status.Failed(), Is.True);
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

    private sealed class RecordingHeuristic(bool stop) : IDtQueryHeuristic
    {
        public readonly List<RcVec3f> Calls = new();

        public float GetCost(RcVec3f neighbourPos, RcVec3f endPos)
        {
            Calls.Add(neighbourPos);
            if (stop && neighbourPos.X >= 1)
                return -1;
            return DtDefaultQueryHeuristic.Default.GetCost(neighbourPos, endPos) * (stop ? 1 : 10);
        }
    }

    private static readonly RcVec3f Start = new(0.5f, 0, 0.5f);
    private static readonly RcVec3f End = new(2.5f, 0, 0.5f);

    [Test]
    public void FindPath_ToleranceDoesNotLeakIntoNextQuery()
    {
        var mesh = CreateMesh();
        var query = new Query(mesh);
        long a = mesh.GetPolyRefBase(mesh.GetTile(0));
        var filter = new DtQueryDefaultFilter();
        var path = new long[8];
        var option = new DtFindPathOption(new RecordingHeuristic(true), 0, 0);
        var first = query.FindPath(a, a | 2, Start, End, filter, option, path, out int count, path.Length, out bool stopped);
        Assert.That(first.IsPartial() && stopped, Is.True);
        Assert.That(path[..count], Is.EqualTo(new[] { a }));

        var second = query.FindPath(a, a | 2, Start, End, filter, DtFindPathOption.NoOption, path, out count, path.Length, out stopped);
        Assert.That(second.Succeeded() && !second.IsPartial() && !stopped, Is.True);
        Assert.That(path[..count], Is.EqualTo(new[] { a, a | 1, a | 2 }));
    }

    [Test]
    public void Sliced_UsesCustomHeuristicAndResetsOnRestart()
    {
        var mesh = CreateMesh();
        var query = new Query(mesh);
        long a = mesh.GetPolyRefBase(mesh.GetTile(0));
        var filter = new DtQueryDefaultFilter();
        var heuristic = new RecordingHeuristic(false);
        var option = new DtFindPathOption(heuristic, 0, 0);
        Assert.That(query.InitSlicedFindPath(a, a | 2, Start, End, filter, option).InProgress(), Is.True);
        query.UpdateSlicedFindPath(1, out _);
        int calls = heuristic.Calls.Count;
        Assert.That(calls, Is.GreaterThanOrEqualTo(2));
        Assert.That(query.InitSlicedFindPath(a, a | 2, Start, End, filter, 0).InProgress(), Is.True);
        Assert.That(query.UpdateSlicedFindPath(8, out _).Succeeded(), Is.True);
        Assert.That(heuristic.Calls, Has.Count.EqualTo(calls));
    }

    [Test]
    public void AnyAngle_RestoresIntermediatePolygon()
    {
        var mesh = CreateMesh();
        var query = new Query(mesh);
        long a = mesh.GetPolyRefBase(mesh.GetTile(0));
        var filter = new DtQueryDefaultFilter();
        var path = new long[3];
        query.InitSlicedFindPath(a, a | 2, Start, End, filter, DtFindPathOption.AnyAngle);
        query.UpdateSlicedFindPath(2, out _);
        Assert.That(query.Flags(a | 2) & DtNodeFlags.DT_NODE_PARENT_DETACHED, Is.Not.Zero);
        Assert.That(query.UpdateSlicedFindPath(8, out _).Succeeded(), Is.True);
        var status = query.FinalizeSlicedFindPath(path, out int count, path.Length);
        Assert.That(status.Has(DtStatus.DT_BUFFER_TOO_SMALL), Is.False);
        Assert.That(path[..count], Is.EqualTo(new[] { a, a | 1, a | 2 }));
        var straight = new DtStraightPath[8];
        var straightStatus = query.FindStraightPath(Start, End, path, count, straight, out _, straight.Length, 0);
        Assert.That(straightStatus.Failed(), Is.False);
    }

    [Test]
    public void Raycast_OneSlotCannotProveDestination()
    {
        var mesh = CreateMesh();
        var query = new Query(mesh);
        long a = mesh.GetPolyRefBase(mesh.GetTile(0));
        var filter = new DtQueryDefaultFilter();
        var hit = new DtRaycastHit { path = new long[1], maxPath = 1 };
        var rayStatus = query.Raycast(a, Start, mesh.GetPolyCenter(a | 1), filter, 0, ref hit, 0);
        Assert.That(hit.t, Is.GreaterThanOrEqualTo(1f));
        Assert.That(hit.pathCount, Is.EqualTo(1));
        Assert.That(rayStatus.Has(DtStatus.DT_BUFFER_TOO_SMALL), Is.True);

        var path = new long[8];
        var shortStatus = query.FindPath(a, a | 2, Start, End, filter, DtFindPathOption.AnyAngle, path, out _, 2, out _);
        Assert.That(shortStatus.Has(DtStatus.DT_BUFFER_TOO_SMALL), Is.True);
        var full = query.FindPath(a, a | 2, Start, End, filter, DtFindPathOption.AnyAngle, path, out int count, path.Length, out _);
        Assert.That(full.Succeeded() && !full.IsPartial(), Is.True);
        Assert.That(path[..count], Is.EqualTo(new[] { a, a | 1, a | 2 }));
    }

    [Test]
    public void AnyAngle_PreservesDirectedPointLinks()
    {
        var mesh = CreateMesh(withPoints: true);
        mesh.GetTile(0).data.polys[1].flags = 0;
        var query = new Query(mesh);
        long a = mesh.GetPolyRefBase(mesh.GetTile(0));
        var path = new long[8];
        var status = query.FindPath(a, a | 2, Start, End, new DtQueryDefaultFilter(), DtFindPathOption.AnyAngle,
            path, out int count, path.Length, out _);
        Assert.That(status.Succeeded() && !status.IsPartial(), Is.True);
        Assert.That(path[..count], Is.EqualTo(new[] { a, a | 3, a | 4, a | 2 }));
    }

    [Test]
    public void PartialPath_CanEndAtSingleVertexLink()
    {
        var mesh = CreateMesh(withPoints: true);
        var tile = mesh.GetTile(0);
        long a = mesh.GetPolyRefBase(tile);
        tile.data.polys[1].flags = 0;
        var query = new Query(mesh);
        var path = new long[8];
        var goal = new RcVec3f(2, 1, 0.5f);
        var status = query.FindPath(a, a | 1, Start, goal, new DtQueryDefaultFilter(),
            DtFindPathOption.NoOption, path, out int count, path.Length, out bool stopped);
        Assert.That(status.IsPartial() && !stopped, Is.True);
        Assert.That(path[..count], Is.EqualTo(new[] { a, a | 3, a | 4 }));
        long last = path[count - 1];
        Assert.That(query.ClosestPointOnPoly(last, goal, out var point, out _).Succeeded(), Is.True);
        Assert.That(point, Is.EqualTo(mesh.GetPolyCenter(last)));
        Assert.That(query.GetPolyHeight(last, goal, out float height).Succeeded(), Is.True);
        Assert.That(height, Is.EqualTo(point.Y));
    }
}

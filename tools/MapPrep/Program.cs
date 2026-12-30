using System.Numerics;
using System.Text;
using TruckLib;
using TruckLib.HashFs;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;
using TruckLib.Sii;

if (args.Length != 2)
{
    Console.Error.WriteLine("Usage: MapPrep <ETS2 installation folder> <cache output file>");
    return 1;
}

var game = Path.GetFullPath(args[0]);
var output = Path.GetFullPath(args[1]);
if (!File.Exists(Path.Combine(game, "base_map.scs")))
{
    Console.Error.WriteLine("The folder does not contain ETS2 map archives.");
    return 1;
}

var archives = Directory.GetFiles(game, "*.scs")
    .Where(path => Path.GetFileName(path) != "dlc_winter.scs")
    .OrderByDescending(path => Path.GetFileName(path).StartsWith("dlc_"))
    .Select(path => (IFileSystem)HashFsReader.Open(path)).ToArray();
var assets = new AssetLoader(archives);
try
{
    var map = new NavigationMap();
    Console.WriteLine("Reading official Europe map...");
    map.Read("/map/europe.mbd", assets);
    var definitions = new Definitions(assets);
    Directory.CreateDirectory(Path.GetDirectoryName(output)!);
    var temporary = output + ".tmp";
    using (var file = File.Create(temporary))
    using (var writer = new BinaryWriter(file))
    {
        writer.Write(Encoding.ASCII.GetBytes("ETS2NAV2"));
        writer.Write(0u);
        uint count = 0;
        int roads = 0, prefabs = 0, skipped = 0;
        foreach (var item in map.MapItems.Values)
        {
            if (item is Road road)
            {
                var paths = definitions.RoadPaths(road).ToArray();
                if (paths.Length == 0) skipped++;
                else roads++;
                foreach (var path in paths) { WriteLane(writer, path); count++; }
            }
            else if (item is Prefab prefab)
            {
                var paths = definitions.PrefabPaths(prefab).ToArray();
                if (paths.Length == 0) skipped++;
                else prefabs++;
                foreach (var path in paths) { WriteLane(writer, path); count++; }
            }
        }
        if (count == 0) throw new InvalidDataException("The map produced no directed lanes.");
        file.Position = 8;
        writer.Write(count);
        Console.WriteLine($"Exported {count:N0} directed paths from {roads:N0} roads and {prefabs:N0} prefabs; {skipped:N0} items had no navigable paths.");
    }
    File.Move(temporary, output, true);
    Console.WriteLine($"Cache written to {output}");
    return 0;
}
finally
{
    foreach (var archive in archives)
        if (archive is IDisposable disposable) disposable.Dispose();
}

static void WriteLane(BinaryWriter writer, Lane lane)
{
    writer.Write(lane.From);
    writer.Write(lane.To);
    writer.Write(lane.Road);
    writer.Write((uint)lane.Points.Length);
    foreach (var point in lane.Points)
    {
        writer.Write(point.X);
        writer.Write(point.Y);
        writer.Write(point.Z);
    }
}

internal sealed class NavigationMap : Map
{
    protected override bool PostProcessItem(MapItem item)
    {
        if (item is Road road)
        {
            road.Left.Terrain = null;
            road.Right.Terrain = null;
            return road.ShowInUiMap;
        }
        if (item is Prefab prefab)
        {
            foreach (var node in prefab.PrefabNodes) node.Terrain = null;
            return prefab.ShowInUiMap;
        }
        return false;
    }

    protected override void OnSectorLoading(Sector sector, int index, int total)
    {
        if (index % 100 == 0) Console.WriteLine($"Map sectors: {index}/{total}");
    }
}

internal record Lane(ulong From, ulong To, Vector3[] Points, bool Road = true);
internal record LocalLane(int From, int To, Vector3[] Points);

internal sealed class Definitions
{
    private const float width = 4.5f;
    private readonly IFileSystem assets;
    private readonly Dictionary<string, Unit> roadUnits = new();
    private readonly Dictionary<string, string> prefabFiles = new();
    private readonly Dictionary<string, (float[] Left, float[] Right)> roadOffsets = new();
    private readonly Dictionary<string, (PrefabDescriptor Descriptor, LocalLane[] Paths)> prefabPaths = new();

    public Definitions(IFileSystem assets)
    {
        this.assets = assets;
        foreach (var file in assets.GetFiles("/def/world/").Where(file => file.EndsWith(".sii")))
        {
            var isRoad = Path.GetFileName(file).StartsWith("road_look");
            var isPrefab = Path.GetFileName(file).StartsWith("prefab.");
            if (!isRoad && !isPrefab) continue;
            var units = SiiFile.Open(file, assets).Units;
            foreach (var unit in units)
            {
                if (isRoad) roadUnits[unit.Name] = unit;
                if (isPrefab && unit.Attributes.TryGetValue("prefab_desc", out var descriptor))
                    prefabFiles[unit.Name.Split('.').Last()] = descriptor.Trim('"');
            }
        }
        Console.WriteLine($"Loaded {roadUnits.Count:N0} road definitions and {prefabFiles.Count:N0} prefab definitions.");
    }

    private (float[] Left, float[] Right) Offsets(string token)
    {
        if (roadOffsets.TryGetValue(token, out var known)) return known;
        if (!roadUnits.TryGetValue("road." + token, out var unit) && !roadUnits.TryGetValue(token, out unit))
            return ([], []);

        int leftCount = unit.Attributes.TryGetValue("lanes_left", out var leftLanes) ? leftLanes.Count : 0;
        int rightCount = unit.Attributes.TryGetValue("lanes_right", out var rightLanes) ? rightLanes.Count : 0;
        // On 2+1 roads the spline already follows the divider. Shifting it
        // by the lane-count difference moves all three lanes by one width.
        var center = leftCount > 0 && rightCount > 0 && leftCount + rightCount != 3 && (leftCount + rightCount) % 2 == 1
            ? (leftCount - rightCount) * width : 0;
        bool divided = leftCount > 0 && rightCount > 0;
        var leftStart = divided ? center - width / 2 : leftCount switch
        {
            0 or 1 => 0,
            _ when leftCount % 2 == 1 => width / 2,
            _ => (leftCount - 1) * width / 2,
        };
        var rightStart = divided ? center + width / 2 : rightCount switch
        {
            0 or 1 => 0,
            _ when rightCount % 2 == 1 => -width / 2,
            _ => -(rightCount - 1) * width / 2,
        };
        var left = Enumerable.Range(0, leftCount).Select(i => leftStart - i * width).ToArray();
        var right = Enumerable.Range(0, rightCount).Select(i => rightStart + i * width).ToArray();
        if (unit.Attributes.TryGetValue("road_offset", out var offset))
        {
            for (int i = 0; i < left.Length; i++) left[i] -= offset;
            for (int i = 0; i < right.Length; i++) right[i] += offset;
        }
        if (unit.Attributes.TryGetValue("lane_offsets_left", out var leftExtra))
            for (int i = 0; i < left.Length && i < leftExtra.Count; i++)
                left[i] -= OffsetX(leftExtra[i]);
        if (unit.Attributes.TryGetValue("lane_offsets_right", out var rightExtra))
            for (int i = 0; i < right.Length && i < rightExtra.Count; i++)
                right[i] += OffsetX(rightExtra[i]);
        // The two-way road's right and left lanes lie on their corresponding
        // physical carriageways. Single-sided templates use a mirrored local
        // model cross-section. Align lane positions in the road's local X
        // basis, then order them consistently along that cross-section.
        if (!divided)
        {
            for (int i = 0; i < left.Length; i++) left[i] = -left[i];
            for (int i = 0; i < right.Length; i++) right[i] = -right[i];
        }
        Array.Sort(left);
        Array.Sort(right);
        return roadOffsets[token] = (left, right);
    }

    private static float OffsetX(object offset) => offset switch
    {
        Vector2 vector => vector.X,
        ValueTuple<int, int> pair => pair.Item1,
        _ => 0,
    };

    private float SingleLaneOffset(Road road, bool atStart)
    {
        var nominal = road.LeftHandTraffic ? width / 2 : -width / 2;
        if ((atStart ? road.BackwardItem : road.ForwardItem) is not Prefab prefab)
            return nominal;

        // Some junctions meet opposite sides of the same road spline.
        // Measure each end independently, keeping the correction within half a lane.
        var point = road.InterpolateCurve(atStart ? 0f : 1f);
        var across = Vector3.Transform(Vector3.UnitX, point.Rotation);
        var center = point.Position + across * nominal;
        var best = float.PositiveInfinity;
        var offset = nominal;
        foreach (var lane in PrefabPaths(prefab))
        {
            if (atStart ? lane.To != road.Node.Uid : lane.From != road.ForwardNode.Uid) continue;
            var anchor = atStart ? lane.Points[^1] : lane.Points[0];
            var gap = Vector3.DistanceSquared(anchor, center);
            if (gap >= best) continue;
            best = gap;
            offset = Math.Clamp(Vector3.Dot(anchor - point.Position, across), -width / 2, width / 2);
        }
        return offset;
    }

    public IEnumerable<Lane> RoadPaths(Road road)
    {
        if (road.Node == null || road.ForwardNode == null || road.Length <= 0) yield break;
        var (left, right) = Offsets(road.RoadType.ToString());
        var previous = road.BackwardItem is Road previousRoad ? Offsets(previousRoad.RoadType.ToString()) : (left, right);
        float startBank = BankAngle(road.Node.Rotation);
        float endBank = BankAngle(road.ForwardNode.Rotation);

        // The nominal right lane runs from the backward node to the forward
        // node in right-hand-traffic regions.
        foreach (var (offsets, start, forward) in new[]
        {
            (left, previous.Item1, road.LeftHandTraffic),
            (right, previous.Item2, !road.LeftHandTraffic),
        })
        {
            for (int lane = 0; lane < offsets.Length; lane++)
            {
                int pieces = Math.Max(1, (int)Math.Ceiling(road.Length / 2));
                var points = new Vector3[pieces + 1];
                var endOffset = offsets[lane];
                var startOffset = start.Length == offsets.Length ? start[lane] : endOffset;
                // On forward single-lane roads with no explicit displacement,
                // the spline follows the lane edge. Mirror the inset for left-hand traffic.
                if (forward && left.Length + right.Length == 1 && endOffset == 0)
                {
                    endOffset = SingleLaneOffset(road, atStart: false);
                    if (startOffset == 0) startOffset = SingleLaneOffset(road, atStart: true);
                }
                for (int i = 0; i <= pieces; i++)
                {
                    float t = (float)i / pieces;
                    var point = road.InterpolateCurve(t);
                    var offset = startOffset + (endOffset - startOffset) * t;
                    // TruckLib's tangent orientation contains yaw and pitch,
                    // but no roll. Interpolate the road nodes' bank and use
                    // that cross-section to keep the lane at surface height.
                    var bank = startBank + (endBank - startBank) * t;
                    var across = new Vector3(MathF.Cos(bank), MathF.Sin(bank), 0);
                    points[i] = point.Position + Vector3.Transform(across, point.Rotation) * offset;
                }
                if (!forward) Array.Reverse(points);
                yield return new Lane(forward ? road.Node.Uid : road.ForwardNode.Uid,
                    forward ? road.ForwardNode.Uid : road.Node.Uid, points);
            }
        }
    }

    private static float BankAngle(Quaternion rotation)
    {
        var direction = Vector3.Transform(-Vector3.UnitZ, rotation);
        var unbanked = MathEx.GetNodeRotation(direction);
        var right = Vector3.Transform(Vector3.UnitX, rotation);
        return MathF.Atan2(Vector3.Dot(right, Vector3.Transform(Vector3.UnitY, unbanked)),
            Vector3.Dot(right, Vector3.Transform(Vector3.UnitX, unbanked)));
    }

    public IEnumerable<Lane> PrefabPaths(Prefab prefab)
    {
        string token = prefab.Model.ToString();
        if (prefab.Nodes.Count == 0 || !prefabFiles.TryGetValue(token, out var descriptorPath)) yield break;
        if (!prefabPaths.TryGetValue(token, out var entry))
        {
            var descriptor = PrefabDescriptor.Open(descriptorPath, assets);
            entry = (descriptor, BuildPrefabPaths(descriptor).ToArray());
            prefabPaths[token] = entry;
        }
        if (entry.Descriptor.Nodes.Count != prefab.Nodes.Count || prefab.Origin >= entry.Descriptor.Nodes.Count) yield break;
        var origin = entry.Descriptor.Nodes[prefab.Origin];
        var rotation = Quaternion.Normalize(prefab.Nodes[0].Rotation * Quaternion.Conjugate(MathEx.GetNodeRotation(origin.Direction)));
        var worldOrigin = prefab.Nodes[0].Position;
        int MapNode(int index) => (index - prefab.Origin + prefab.Nodes.Count) % prefab.Nodes.Count;
        foreach (var path in entry.Paths)
        {
            ulong from = prefab.Nodes[MapNode(path.From)].Uid;
            ulong to = prefab.Nodes[MapNode(path.To)].Uid;
            var points = path.Points.Select(p => worldOrigin + Vector3.Transform(p - origin.Position, rotation)).ToArray();
            yield return new Lane(from, to, points, false);
        }
    }

    private static IEnumerable<LocalLane> BuildPrefabPaths(PrefabDescriptor descriptor)
    {
        for (int from = 0; from < descriptor.Nodes.Count; from++)
        {
            foreach (var first in descriptor.Nodes[from].InputLines.Where(i => i >= 0 && i < descriptor.NavCurves.Count))
            {
                var parent = new Dictionary<int, int> { [first] = -1 };
                var queue = new Queue<int>();
                queue.Enqueue(first);
                while (queue.TryDequeue(out int current))
                {
                    foreach (var next in descriptor.NavCurves[current].NextLines)
                        if (next >= 0 && next < descriptor.NavCurves.Count && parent.TryAdd(next, current)) queue.Enqueue(next);
                }
                for (int to = 0; to < descriptor.Nodes.Count; to++)
                {
                    if (from == to) continue;
                    foreach (var last in descriptor.Nodes[to].OutputLines.Where(parent.ContainsKey))
                    {
                        var chain = new Stack<int>();
                        for (int i = last; i != -1; i = parent[i]) chain.Push(i);
                        var points = new List<Vector3>();
                        foreach (var index in chain)
                        {
                            var curve = descriptor.NavCurves[index];
                            var length = Vector3.Distance(curve.StartPosition, curve.EndPosition);
                            int pieces = Math.Max(1, (int)Math.Ceiling(length / 1.5f));
                            var startTangent = Vector3.Transform(new Vector3(0, 0, -length), curve.StartRotation);
                            var endTangent = Vector3.Transform(new Vector3(0, 0, -length), curve.EndRotation);
                            for (int i = 0; i <= pieces; i++)
                                points.Add(HermiteSpline.Interpolate(curve.StartPosition, curve.EndPosition,
                                    startTangent, endTangent, (float)i / pieces));
                        }
                        if (points.Count >= 2) yield return new LocalLane(from, to, points.ToArray());
                    }
                }
            }
        }
    }
}

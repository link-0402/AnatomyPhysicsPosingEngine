using System.Numerics;

namespace LinkIk;

public sealed partial class RigidSurface {
    sealed partial class Tree {
        // Runs only share a transform when the full influence lists match, not just the bone masks.
        public (int Start, int Count)[][] Runs = [];
        public double[] LeafVolumes = [];
        public double Volume;

        void BuildBinding(BodyData body) {
            LeafVolumes = new double[Nodes.Length];
            for (int id = 0; id < Nodes.Length; id++) {
                ref readonly var n = ref Nodes[id];
                for (int j = n.Start; j < n.Start + n.Count; j++) {
                    var t = Faces[j];
                    var a = Rest[t.A];
                    LeafVolumes[id] += Vector3.Dot(a, Vector3.Cross(Rest[t.B] - a, Rest[t.C] - a));
                }
                Volume += LeafVolumes[id];
            }
            Runs = new (int, int)[Batches.Length][];
            for (int batch = 0; batch < Batches.Length; batch++) {
                var ids = Batches[batch].Indices;
                List<(int, int)> runs = [];
                for (int i = 0; i < ids.Length;) {
                    int first = ids[i++];
                    var weights = body.Weights(Vertices[first]);
                    int end = first + 1;
                    while (i < ids.Length && ids[i] == end && weights.SequenceEqual(body.Weights(Vertices[end]))) {
                        i++;
                        end++;
                    }
                    runs.Add((first, end - first));
                }
                Runs[batch] = runs.ToArray();
            }
        }
    }

    sealed partial class Obstacle {
        public void Bind() {
            Reliable = region.Reliable;
            if (!Reliable) return;
            var skin = pose.Skin;
            var main = skin[tree!.Bones[0]];
            // Measure directly in world space if the inverse would distort distances.
            var gram = main * Matrix4x4.Transpose(main);
            bool rigid = MathF.Abs(gram.M11 - 1) + MathF.Abs(gram.M22 - 1) + MathF.Abs(gram.M33 - 1)
                + MathF.Abs(gram.M12) + MathF.Abs(gram.M13) + MathF.Abs(gram.M23) < 1e-6f;
            Inverse = Matrix4x4.Identity;
            ulong moved = 0;
            if (rigid) {
                Matrix4x4.Invert(main, out Inverse);
                foreach (int i in tree.Bones)
                    if (skin[i] != main) moved |= 1UL << i;
            } else moved = ulong.MaxValue;

            ulong changed = moved | previous;
            previous = moved;
            if (changed == 0) return;
            for (int i = 0; i < tree.Batches.Length; i++) {
                var mask = tree.Batches[i].Mask;
                if ((mask & changed) == 0) continue;
                foreach (var (first, count) in tree.Runs[i]) {
                    if ((mask & moved) == 0) {
                        tree.Rest.AsSpan(first, count).CopyTo(points.AsSpan(first));
                    } else if (count < 4) {
                        for (int v = first; v < first + count; v++)
                            points[v] = Vector3.Transform(pose.Blend(tree.Vertices[v]), Inverse);
                    } else {
                        Matrix4x4 blend = default;
                        foreach (var w in pose.Body.Weights(tree.Vertices[first]))
                            blend += skin[w.Bone] * w.Weight;
                        var transform = blend * Inverse;
                        for (int v = first; v < first + count; v++)
                            points[v] = Vector3.Transform(tree.Rest[v], transform);
                    }
                }
            }
            motion.Low = new(float.PositiveInfinity);
            motion.High = new(float.NegativeInfinity);
            // Replace the rest contribution of just the deformed leaves. A solid
            // can flatten completely while each individual face still has area.
            double volume = tree.Volume;
            Refit(0, changed, moved, ref volume);
            if (solid && !(Math.Abs(volume) > 1e-6 * Math.Abs(tree.Volume))) Reliable = false;
        }

        void Refit(int id, ulong changed, ulong moved, ref double volume) {
            ulong mask = tree!.Masks[id];
            if ((mask & changed) == 0) return;
            ref var n = ref Nodes[id];
            if (n.Count == 0) {
                Refit(n.Start, changed, moved, ref volume);
                Refit(n.Start + 1, changed, moved, ref volume);
                n.Enclose(Nodes[n.Start], Nodes[n.Start + 1]);
            } else if ((mask & moved) == 0) {
                // This leaf has returned to the validated rest shape.
                n = tree.Nodes[id];
            } else {
                var low = new Vector3(float.PositiveInfinity);
                var high = new Vector3(float.NegativeInfinity);
                volume -= tree.LeafVolumes[id];
                for (int i = n.Start; i < n.Start + n.Count; i++) {
                    var t = tree.Faces[i];
                    var a = points[t.A];
                    var b = points[t.B];
                    var c = points[t.C];
                    low = Vector3.Min(low, Vector3.Min(a, Vector3.Min(b, c)));
                    high = Vector3.Max(high, Vector3.Max(a, Vector3.Max(b, c)));
                    var normal = Vector3.Cross(b - a, c - a);
                    volume += Vector3.Dot(a, normal);
                    float area = normal.LengthSquared();
                    if (!(area > 0 && float.IsFinite(area))) Reliable = false;
                }
                n.Low = low;
                n.High = high;
                motion.Low = Vector3.Min(motion.Low, Vector3.Min(low, tree.Nodes[id].Low));
                motion.High = Vector3.Max(motion.High, Vector3.Max(high, tree.Nodes[id].High));
            }
        }
    }
}

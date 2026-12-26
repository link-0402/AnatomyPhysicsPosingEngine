using System.Diagnostics;
using Dalamud.Plugin;
using Dalamud.Plugin.Ipc;
using Dalamud.Plugin.Services;
using FFXIVClientStructs.FFXIV.Client.Game.Object;
using FFXIVClientStructs.FFXIV.Client.Graphics.Render;
using FFXIVClientStructs.FFXIV.Client.Graphics.Scene;
using FFXIVClientStructs.FFXIV.Client.System.Resource.Handle;
using FFXIVClientStructs.Havok.Animation.Rig;
using FFXIVClientStructs.Havok.Common.Base.Math.QsTransform;
using ObjectType = FFXIVClientStructs.FFXIV.Client.Graphics.Scene.ObjectType;

namespace Ape.Game;

/// <summary>
/// Copies drawn characters out of the game as plain data for a BodyReader, and their pose of the moment. One per
/// plugin. Everything but Reader is for the frame thread only (framework update or UI draw), and an address handed in
/// must be of an object that exists this frame. Works without Penumbra.
/// </summary>
public sealed unsafe class CharacterCapture {
    internal const int MaxPartials = 64;
    const int MaxBones = 4096, MaxModels = 64;
    /// <summary>Render.Model's flags, which ClientStructs doesn't name. Bit 0 is off for gear that another piece hides.</summary>
    const int ModelFlags = 0x28;
    const long AskAgainMs = 10_000;

    readonly IPluginLog log;
    readonly ICallGateSubscriber<ushort[], Dictionary<string, HashSet<string>>?[]> resourcePaths;
    readonly ICallGateSubscriber<string, int, string> resolvePath;
    // By object index, loaded file and race: the game path the file was asked for as, null if Penumbra doesn't list it.
    readonly Dictionary<(ushort Index, string File, ushort Race), string?> gamePaths = [];
    // By draw object, compared and never followed: when Penumbra is asked again after it had no answer.
    readonly Dictionary<nint, long> askAgain = [];
    readonly BoneFinder finder = new();

    public CharacterCapture(IDalamudPluginInterface plugin, IDataManager data, IPluginLog log) {
        this.log = log;
        resourcePaths = plugin.GetIpcSubscriber<ushort[], Dictionary<string, HashSet<string>>?[]>("Penumbra.GetGameObjectResourcePaths.V5");
        resolvePath = plugin.GetIpcSubscriber<string, int, string>("Penumbra.ResolveGameObjectPath");
        Reader = new(path => data.FileExists(path) ? data.GetFile(path)?.Data : null);
    }

    /// <summary>Reads what Copy gives. Not on the frame thread.</summary>
    public BodyReader Reader { get; }

    /// <summary>Milliseconds spent waiting for Penumbra's answers so far.</summary>
    internal double Asking { get; private set; }

    /// <summary>
    /// The character as it is drawn now. Null while it isn't drawn (yet), and for anything but a person. Under a
    /// millisecond, but for the first look at new files, which asks Penumbra.
    /// </summary>
    public CharacterInput? Copy(nint character) => Copy(character, out _);

    /// <summary>answered is false when Penumbra is there and didn't say what the files stand for: ask again later.</summary>
    internal CharacterInput? Copy(nint character, out bool answered) {
        answered = true;
        var human = Drawn(character);
        if (human == null) return null;
        if (Scan(&human->CharacterBase, 0, true).Snapshot() is not { } draw) return null;
        ushort index = ((GameObject*)character)->ObjectIndex;
        answered = AskGamePaths(index, (nint)human, draw.Race, draw.Slots);
        var models = Array.ConvertAll(draw.Slots, m => new ModelInput(m.File,
            gamePaths.GetValueOrDefault((index, m.File, draw.Race)), m.Attributes, m.Shapes, m.Hidden));
        return new(draw.Race, Array.ConvertAll(draw.Partials, p => p.Skeleton), models, RaceFile(index));
    }

    /// <summary>Forgets what Penumbra said about files, so the next Copy asks again.</summary>
    internal void Forget() {
        gamePaths.Clear();
        askAgain.Clear();
    }

    /// <summary>Tells apart two people who had the same address one after the other.</summary>
    internal static uint Person(nint character) => character == 0 ? 0 : ((GameObject*)character)->EntityId;

    /// <summary>What it is drawn by, 0 for nothing. To compare, never to follow.</summary>
    internal static nint DrawObject(nint character) => character == 0 ? 0 : (nint)((GameObject*)character)->DrawObject;

    /// <summary>The human.pbd the character's collection serves. Null: the game's own.</summary>
    internal string? RaceFile(nint character) => RaceFile(((GameObject*)character)->ObjectIndex);

    /// <summary>
    /// A number that changes with the character's race, models, their masks, hidden gear and skeletons, 0 while Copy
    /// would give null. Quick, without garbage. It goes by file names: a file overwritten in place doesn't change it.
    /// </summary>
    public ulong Signature(nint character) {
        var human = Drawn(character);
        return human == null ? 0 : Scan(&human->CharacterBase, 0, false).Signature;
    }

    /// <summary>For one occupant and draw, including copies in group pose. Zero while Snapshot would give null.</summary>
    public ulong DrawSignature(nint character) => Scan(DrawnBase(character), character, false).Signature;

    /// <summary>Copies the drawn slots and bones, including on an unanimated character or minion. No IPC.</summary>
    public DrawSnapshot? Snapshot(nint character) => Scan(DrawnBase(character), character, true).Snapshot();

    static DrawScan Scan(CharacterBase* drawn, nint character, bool copy) {
        if (drawn == null) return default;
        bool human = drawn->GetModelType() == CharacterBase.ModelType.Human;
        var skeleton = drawn->Skeleton;
        var scan = new DrawScan(human ? ((Human*)drawn)->RaceSexId : (ushort)0, human, copy);
        if (character != 0)
            scan.Owner(character, ((GameObject*)character)->ObjectIndex, Person(character), (nint)drawn, (nint)skeleton);
        int slots = Math.Min(drawn->SlotCount, MaxModels);
        for (int slot = 0; slot < slots; slot++) {
            var model = drawn->Models[slot];
            if (model == null || model->ModelResourceHandle == null) continue;
            var file = FileName(&model->ModelResourceHandle->ResourceHandle);
            scan.Slot(slot, (nint)model, (nint)model->ModelResourceHandle, file, model->EnabledAttributeIndexMask,
                model->EnabledShapeKeyIndexMask, *(uint*)((byte*)model + ModelFlags));
        }
        for (int p = 0; p < Partials(skeleton); p++) {
            var partial = &skeleton->PartialSkeletons[p];
            var havok = Readable(partial->GetHavokPose(0));
            var handle = partial->SkeletonResourceHandle;
            scan.Partial(p, Identity(partial, havok), (nint)handle, handle != null ? FileName((ResourceHandle*)handle) : default,
                copy && havok != null ? CopySkeleton(havok) : null);
        }
        return scan;
    }

    /// <summary>
    /// The character's bones as they are now, for a body read from it: inverse(body.Bones[i].Reference) * into.Bones[i]
    /// takes a rest vertex to where it is drawn, in model space. False, with into as it was, while the character isn't
    /// drawn, in the first frame it is, or when its skeleton isn't the one the body was read on. Each frame. Garbage only
    /// the first time and after a change of body or skeleton, so keep one LivePose per character.
    /// </summary>
    public bool Pose(nint character, CharacterBody body, LivePose into) => Pose(character, body.Bones, null, into);

    /// <summary>
    /// The same for a body that was measured and let go of: only the bones its spots need, or only these, as from
    /// BodyMeasures.NeededBy. The others in into.Bones hold anything.
    /// </summary>
    public bool Pose(nint character, BodyMeasures body, LivePose into, int[]? only = null) => Pose(character, body.Bones, only ?? body.Needed, into);

    /// <summary>
    /// For a LivePose prepared with this outfit and its snapshot. False leaves the last pose intact, including
    /// when a redraw has replaced the character or one of its skeletons. Call once a frame, after animation.
    /// </summary>
    public bool Pose(nint character, Outfit outfit, LivePose into, int[]? only = null) {
        var drawn = ReadableDraw(character, out bool controls);
        if (!into.Matches(outfit, drawn == null ? 0 : Scan(drawn, character, false).Signature, controls, Environment.TickCount64)) return false;
        return Fits(drawn->Skeleton, outfit.Map!, into) && ReadPose(drawn->Skeleton, Partials(drawn->Skeleton), only, into);
    }

    internal static bool Pose(nint character, ulong draw, ushort race, OutfitMap map, LivePose into, int[] only, out bool misfit) {
        misfit = false;
        var drawn = ReadableDraw(character, out bool controls);
        if (!into.Ready(drawn == null ? 0 : draw, controls, Environment.TickCount64)) return false;
        ushort actual = drawn->GetModelType() == CharacterBase.ModelType.Human ? ((Human*)drawn)->RaceSexId : (ushort)0;
        misfit = race != actual || !Fits(drawn->Skeleton, map, into);
        return !misfit && ReadPose(drawn->Skeleton, Partials(drawn->Skeleton), only, into);
    }

    static bool Fits(Skeleton* skeleton, OutfitMap map, LivePose into) {
        if (map.Indices != into.Map) return false;
        int count = Partials(skeleton);
        foreach (var (ordinal, expected) in map.Partials) {
            if ((uint)ordinal >= count) return false;
            var havok = Readable(skeleton->PartialSkeletons[ordinal].GetHavokPose(0));
            if (havok == null || havok->Bones.Length != expected.Bones.Length) return false;
            for (int b = 0; b < havok->Bones.Length; b++)
                if (!LivePose.SameBone(expected, b, Name(havok, b), havok->ParentIndices[b], Transform(havok->ReferencePose[b]))) return false;
        }
        return true;
    }

    bool Pose(nint character, Bone[] body, int[]? only, LivePose into) {
        var human = ReadableDraw(character, out bool controls);
        if (human != null && human->GetModelType() != CharacterBase.ModelType.Human) human = null;
        if (!into.Ready((ulong)human, controls, Environment.TickCount64)) return false;
        var skeleton = human->Skeleton;
        int count = Partials(skeleton);
        bool same = into.Body == body && into.Partials.Count == count;
        for (int p = 0; p < count && same; p++) same = into.Partials[p] == Identity(&skeleton->PartialSkeletons[p]);
        if (!same) {
            into.Partials.Clear();
            for (int p = 0; p < count; p++) into.Partials.Add(Identity(&skeleton->PartialSkeletons[p]));
            into.Fit(body, Find(body, skeleton, count));
        }
        return ReadPose(skeleton, count, only, into);
    }

    static bool ReadPose(Skeleton* skeleton, int count, int[]? only, LivePose into) {
        // A skeleton that doesn't fit is remembered too.
        if (into.Map is not { } map) return false;

        var poses = stackalloc hkQsTransformf*[MaxPartials];
        for (int p = 0; p < count; p++) poses[p] = null;
        // First the skeletons they are in, as a pose that isn't whole must change nothing.
        int needed = only?.Length ?? map.Length;
        for (int i = 0; i < needed; i++) {
            int b = only != null ? only[i] : i;
            if ((uint)b >= map.Length) return false;
            int p = map[b].Partial;
            if (poses[p] != null) continue;
            var current = skeleton->PartialSkeletons[p].GetHavokPose(0);
            var havok = Readable(current);
            if (havok == null) return false;
            var pose = current->GetSyncedPoseModelSpace();
            if (pose == null || pose->Data == null || pose->Length != havok->Bones.Length) return false;
            poses[p] = pose->Data;
        }
        for (int i = 0; i < needed; i++) {
            int b = only != null ? only[i] : i;
            into.Bones[b] = Transform(poses[map[b].Partial][map[b].Bone]).Matrix;
        }
        var place = skeleton->Transform;
        into.World = new BoneTransform(place.Position, place.Rotation, place.Scale).Matrix;
        return true;
    }

    static CharacterBase* DrawnBase(nint character) {
        if (character == 0) return null;
        var drawn = ((GameObject*)character)->DrawObject;
        if (drawn == null || drawn->Object.GetObjectType() != ObjectType.CharacterBase) return null;
        var body = (CharacterBase*)drawn;
        return body->Models != null && Partials(body->Skeleton) > 0 ? body : null;
    }

    // The game makes the object first, then loads into it, and gives the body its first animation
    // in the frame it shows it or the next.
    static Human* Drawn(nint character) {
        var drawn = ReadableDraw(character, out bool controls);
        return controls && drawn->GetModelType() == CharacterBase.ModelType.Human ? (Human*)drawn : null;
    }

    static CharacterBase* ReadableDraw(nint character, out bool controls) {
        controls = false;
        var drawn = DrawnBase(character);
        if (drawn == null) return null;
        var body = &drawn->Skeleton->PartialSkeletons[0];
        if (Readable(body->GetHavokPose(0)) == null) return null;
        var animated = body->GetHavokAnimatedSkeleton(0);
        controls = animated != null && animated->AnimationControls.Length > 0;
        return drawn;
    }

    static int Partials(Skeleton* skeleton) =>
        skeleton == null || skeleton->PartialSkeletons == null ? 0 : Math.Min((int)skeleton->PartialSkeletonCount, MaxPartials);

    // UTF-8, as mod folders have names in any language. Penumbra can put "|collection|" in front.
    static ReadOnlySpan<byte> FileName(ResourceHandle* handle) {
        ReadOnlySpan<byte> name = handle->FileName.AsSpan();
        if (name.Length > 0 && name[0] == '|' && name[1..].IndexOf((byte)'|') is var end and >= 0) name = name[(end + 2)..];
        return name;
    }

    // The pose's skeleton when its arrays can be read.
    static hkaSkeleton* Readable(hkaPose* pose) {
        var havok = pose != null ? pose->Skeleton : null;
        if (havok == null || havok->Bones.Data == null || havok->ParentIndices.Data == null || havok->ReferencePose.Data == null) return null;
        int count = havok->Bones.Length;
        return count is > 0 and <= MaxBones && havok->ParentIndices.Length >= count && havok->ReferencePose.Length == count ? havok : null;
    }

    static PartialIdentity Identity(PartialSkeleton* partial) => Identity(partial, Readable(partial->GetHavokPose(0)));

    static PartialIdentity Identity(PartialSkeleton* partial, hkaSkeleton* havok) {
        var handle = partial->SkeletonResourceHandle;
        return new((nint)havok, havok != null ? havok->Bones.Length : 0, handle != null ? handle->Id : 0);
    }

    // The lowest bit is a flag.
    static ReadOnlySpan<byte> Name(hkaSkeleton* havok, int bone) =>
        System.Runtime.InteropServices.MemoryMarshal.CreateReadOnlySpanFromNullTerminated((byte*)((nint)havok->Bones[bone].Name.StringAndFlag & ~1));

    // Where the body's bones are in these skeletons, null when they aren't its own.
    (int Partial, int Bone)[]? Find(Bone[] body, Skeleton* skeleton, int count) {
        finder.Start(body);
        for (int p = 0; p < count; p++) {
            var havok = Readable(skeleton->PartialSkeletons[p].GetHavokPose(0));
            if (havok == null) continue;
            for (int b = 0; b < havok->Bones.Length; b++)
                if (!finder.Add(p, b, Name(havok, b), havok->ParentIndices[b], Transform(havok->ReferencePose[b]))) return null;
        }
        return finder.Finish();
    }

    static SkeletonInput CopySkeleton(hkaSkeleton* havok) {
        int count = havok->Bones.Length;
        var input = new SkeletonInput(new string[count], new int[count], new BoneTransform[count]);
        for (int b = 0; b < count; b++) {
            input.Bones[b] = havok->Bones[b].Name.String ?? "";
            input.Parents[b] = havok->ParentIndices[b];
            input.Reference[b] = Transform(havok->ReferencePose[b]);
        }
        return input;
    }

    static BoneTransform Transform(in hkQsTransformf t) => new(new(t.Translation.X, t.Translation.Y, t.Translation.Z),
        new(t.Rotation.X, t.Rotation.Y, t.Rotation.Z, t.Rotation.W), new(t.Scale.X, t.Scale.Y, t.Scale.Z));

    // What each file was asked for as says the race it is made for. A mod's file can have any name, and a file of the
    // game's own can stand in for another race's, so only Penumbra knows. Without its answer the reader goes by the file.
    // False: it is there and gave none.
    bool AskGamePaths(ushort index, nint drawn, ushort race, CapturedSlot[] models) {
        if (models.All(m => gamePaths.ContainsKey((index, m.File, race)))) return true;
        if (!resourcePaths.HasFunction) return true;
        long now = Environment.TickCount64;
        if (askAgain.TryGetValue(drawn, out long until) && now < until) return false;
        Dictionary<string, HashSet<string>>? listed = null;
        long start = Stopwatch.GetTimestamp();
        try {
            listed = resourcePaths.InvokeFunc([index]) is [var first, ..] ? first : null;
        } catch (Exception e) {
            log.Debug(e, "Penumbra didn't say which game paths a character's files stand for.");
        }
        Asking += Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        if (listed is not { Count: > 0 }) {
            if (askAgain.Count > 64) askAgain.Clear();
            askAgain[drawn] = now + AskAgainMs;
            return false;
        }
        askAgain.Remove(drawn);
        var byFile = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
        string own = $"c{race:D4}";
        foreach (var (file, paths) in listed) {
            // The one for the character's own race if there are several, else for any person's.
            string? path = paths.Where(p => p.EndsWith(".mdl", StringComparison.OrdinalIgnoreCase)).Order(StringComparer.Ordinal)
                .MinBy(p => Path.GetFileName(p) is var name && name.StartsWith(own, StringComparison.OrdinalIgnoreCase) ? 0 : name.StartsWith('c') ? 1 : 2);
            if (path != null) byFile[file.Replace('\\', '/')] = path;
        }
        if (gamePaths.Count > 1024) gamePaths.Clear();
        foreach (var model in models) gamePaths[(index, model.File, race)] = byFile.GetValueOrDefault(model.File.Replace('\\', '/'));
        return true;
    }

    string? RaceFile(ushort index) {
        long start = Stopwatch.GetTimestamp();
        try {
            return resolvePath.HasFunction && resolvePath.InvokeFunc("chara/xls/boneDeformer/human.pbd", index) is { Length: > 0 } file ? file : null;
        } catch (Exception e) {
            log.Debug(e, "Penumbra didn't say which race file a character has.");
            return null;
        } finally {
            Asking += Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        }
    }
}

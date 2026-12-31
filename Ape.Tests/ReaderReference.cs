using Ape;

// The reader before the split. Compare the contents of the slices, however they are stored.
static class ReaderReference
{
    static object[] Drawn(DrawnModel model) => [model.Bones, model.Meshes.Select(m => new object[] {
        m.Material, m.Slots, m.Positions.ToArray(), m.Normals.ToArray(), m.Bones.ToArray(), m.Weights.ToArray(), m.Triangles.ToArray()
    }).ToArray()];

    static ulong Measures(BodyMeasures m) => CrowdBench.Digest(new object[] { m.Race, m.Whole, m.Problems, m.Bones, m.Needed, m.Shape, m.Parts });

    // Keep the whole surface, and where a ball first meets it down the middle and on either side.
    static ulong Hits(HitSurface? surface, Bone[] bones)
    {
        if (surface == null) return 0;
        var pose = new PosedHits();
        var take = surface.Where(_ => true);
        if (!pose.Set(surface, Array.ConvertAll(bones, b => b.Reference))) throw new InvalidOperationException("The surface doesn't fit its bones.");
        var hits = new List<SkinHit?>();
        for (int row = 1; row <= 40; row++)
            for (int side = -1; side <= 1; side++)
            {
                float x = side * .08f, y = row * .05f;
                hits.Add(pose.Hit(new(x, y, .5f), new(x, y, -.5f), .01f, take, out var hit) ? hit : null);
            }
        return CrowdBench.Digest(new object[] { surface, hits.ToArray() });
    }

    public static void Check(Action<string, bool, string> check, string name, CharacterInput input, Func<string, byte[]> bytes,
        ulong drawn, ulong read, ulong measured, ulong hits, string? folder = null)
    {
        var models = input.Models.Select(m => Drawn(DrawnModel.Read(bytes(m.File), m.Attributes, m.Shapes))).ToArray();
        var reader = new BodyReader(bytes);
        var body = reader.Read(input);
        ulong Body(CharacterBody b)
        {
            // A mod's file name includes wherever the fixtures were unpacked.
            var meshes = b.Meshes.Select(m => folder != null && Path.IsPathRooted(m.File)
                ? m with { File = Path.GetRelativePath(folder, m.File).Replace('\\', '/') } : m).ToArray();
            return CrowdBench.Digest(new object[] { b.Race, b.Whole, b.Problems, b.Bones, meshes,
                b.Rest, b.Normals, b.SkinBones, b.SkinWeights, b.Areas, b.Sides, b.Corners });
        }

        var changes = new List<string>();
        if (CrowdTests.Find(body.Bones, input.Skeletons) == null) changes.Add("the reference pose no longer fits the body");
        void Compare(string part, ulong actual, ulong before)
        {
            if (actual != before) changes.Add($"{part} was {before:X16}, now {actual:X16}");
        }
        Compare("models", CrowdBench.Digest(models), drawn);
        Compare("body", Body(body), read);
        Compare("measures", Measures(body.Measures()), measured);
        Compare("hits", Hits(HitSurface.From(body), body.Bones), hits);

        void CheckHits(string part, HitReading result, bool alone)
        {
            if (result.Failure != null) changes.Add($"{part} failed: {result.Failure}");
            if (result.Whole != body.Whole || !result.Bones.SequenceEqual(body.Bones)) changes.Add($"{part} read a different body");
            if (alone != (result.Measures == null)) changes.Add($"{part} returned {(alone ? "extra" : "no")} measures");
            if (result.Measures is { } m) Compare("measures with hits", Measures(m), measured);
            Compare(part, Hits(result.Surface, result.Bones), hits);
        }

        // A fresh reader cannot reuse the files kept by Read.
        var light = new BodyReader(bytes);
        Compare("light measures", Measures(light.Measure(input)), measured);
        CheckHits("late hits", light.MeasureHits(input, true), true);
        CheckHits("hits with measures", new BodyReader(bytes).MeasureHits(input, false), false);

        // Hits first. The body can go between requests, the binding and measures stay.
        var outfit = reader.Open(OutfitInput.From(input));
        int files = reader.FilesRead;
        var ready = OutfitAnswer.Ready(new(1, 1), outfit);
        var buffers = new Scratch();
        var first = ready.Read(Make.Hits, buffers);
        CheckHits("outfit hits", first, true);
        Compare("outfit measures", Measures(ready.Read(Make.Measures, buffers).Measures!), measured);
        var inspected = outfit.Body;
        Compare("outfit body", Body(inspected), read);
        var prepared = light.PrepareMeasures(new(1, 1), OutfitInput.From(input));
        CheckHits("prepared measures and hits", prepared.Read(Make.Both, buffers), false);
        if (reader.FilesRead != files || first.Bones != inspected.Bones || outfit.Measures.Bones != first.Bones ||
            outfit.Measures.Shape != inspected.Shape() || outfit.Measures.Parts != inspected.Parts())
            changes.Add("the outfit was read or measured again");
        check($"reader: {name} to the bit", changes.Count == 0, string.Join(" / ", changes));
    }

    public static void Real(string root, Action<string, bool, string> check)
    {
        foreach (var (name, drawn, read, measured, hits) in Cases)
        {
            string file = Path.Combine(root, name + ".json");
            string folder = Path.GetDirectoryName(file)!;
            Check(check, name, ReaderCases.Load(file), path => File.ReadAllBytes(Path.Combine(folder, "files", path)), drawn, read, measured, hits, folder);
        }
    }

    static readonly (string Name, ulong Drawn, ulong Read, ulong Measured, ulong Hits)[] Cases = [
        ("reader/mens_c0101", 0x3B796AB796087F5A, 0x7CBF8DD92A22A80D, 0x705B7C9152D60BFE, 0x9A7966C2E0005041),
        ("reader/mens_c0201", 0x1F530E2C06133DBA, 0x9E333BA2C5D7AB46, 0xE3DFBA458A3112C6, 0x9C350E78E167CC64),
        ("reader/mens_c0301", 0xD8036B690CB5228A, 0x2225E803FEACC620, 0xC4BA9B8879D98B6D, 0xE2B971EDBDC1277E),
        ("reader/mens_c0401", 0xC72D69F5ED32DC11, 0x032D7FDF3FC472C9, 0x373E2B46524F2841, 0xC0AF991CD91A3F13),
        ("reader/mens_c0501", 0xFB29E171E38F900D, 0x99F1A02152626A58, 0xF08533FF751EC272, 0x72FF8109C67FDE1E),
        ("reader/mens_c0601", 0x9BAB38E3E9A51127, 0x0E1B3B71D7657F53, 0x3863F5D43E424C6F, 0xCBF8D5BF01063D82),
        ("reader/mens_c0701", 0x70172C532AD927D1, 0x8BD91AECFF4B26AF, 0x5F7DEB7D0A4D5D09, 0x47F0D28E5EA082E1),
        ("reader/mens_c0801", 0x18EEAC58AE96FFF9, 0x105588CAB6EFF06A, 0x00C579D7F9989FBD, 0xA46C9435FE507CF1),
        ("reader/mens_c0901", 0xA8675930CFA10FD2, 0xD1558831DC9989C4, 0x10F22D22293B4890, 0xD1B95860CFD21F64),
        ("reader/mens_c1001", 0xAB91A3D4C2F551AD, 0xD1CFA826609269C6, 0x9772914496EE4297, 0x5B82DC28287AAF40),
        ("reader/mens_c1101", 0x2D79E57846110C6F, 0x5E00E7E09345D2C1, 0x5872C3DC8521762B, 0x0000000000000000),
        ("reader/mens_c1201", 0xD507B5E3A2623824, 0xC82C8D09FD85C48D, 0x459929EDDD171F5B, 0x0000000000000000),
        ("reader/mens_c1301", 0x272629C45576383D, 0xB671136A238E1C01, 0x1C998CB6AF3D6FB2, 0x414EE661B7976EF2),
        ("reader/mens_c1401", 0x475265F2EBEC066B, 0xE9733C7BD0A8DD68, 0xC9C9B23E3437F381, 0x656BE0B581CAACAF),
        ("reader/mens_c1501", 0xA0385CC90BF9575D, 0xE367E69864E0DD8B, 0xBAB135B8D1DB32CD, 0x781B6B11AA94F4A7),
        ("reader/mens_c1601", 0x52B645CAF93851EE, 0x1F775F591CB5D65F, 0x032E561AD1291DC8, 0xC59EE54139C61B53),
        ("reader/mens_c1701", 0x5053F6F05A559798, 0xA01280E5B851CCB4, 0x0098C0D3A02662C7, 0xAA46BFA2003CDABA),
        ("reader/mens_c1801", 0x81DEFB8CE77D407C, 0x88812818C2DA341F, 0x6B4AF4E903909EE9, 0x7D2438E62C37BB09),
        ("reader/vanilla_c0101", 0x66AF38FF93603151, 0x06D9F69E2913C5CF, 0x4A9F7530B498E61A, 0x997CEA79352DC9C8),
        ("reader/vanilla_c0201", 0xD67DD5DA2A67F143, 0x8D685430326A09D6, 0x476CA52BB18E75B1, 0x31375155575BEDD9),
        ("reader/vanilla_c0301", 0xD6285FC3ECB66114, 0x62990E0CBE45EFB3, 0x1D972F7A11A168BF, 0xF7DBC7E97D88B781),
        ("reader/vanilla_c0401", 0xDF5991CB3FB4E238, 0xEBA2FDE210937B57, 0x67D317EA9D6895A5, 0x924D0E419AE65C66),
        ("reader/vanilla_c0501", 0x2311AF9D3C044229, 0x5061625FFC3067B7, 0xEC9580DBC0A1DB01, 0xD0C17ACF01404641),
        ("reader/vanilla_c0601", 0x704C1F83D1E83839, 0x1E88601A370CD270, 0x06601459BB4AA436, 0x3FBBF253333EB7F0),
        ("reader/vanilla_c0701", 0x7559BDFCBC8E16F5, 0xE76CF86C38EEE667, 0x368D79FEDC0419FA, 0x75EC1B48862F8792),
        ("reader/vanilla_c0801", 0xFC3438AAFA2F7E09, 0xCED20C656CD42D2B, 0x984F225C2A2D1799, 0x21E614CED7AE0F83),
        ("reader/vanilla_c0901", 0xE6F60695BFC470C3, 0x81C3C5FE70D526CE, 0x6113CC9957562054, 0x47D1E48EB10D7FEF),
        ("reader/vanilla_c1001", 0x32816B26FD88186A, 0xD7A41F111D51343C, 0x2BEC80E1CE338782, 0x160661256B212221),
        ("reader/vanilla_c1101", 0xC8A983DFD580D1F3, 0x7A9D87F2B97B0A84, 0xB05CFE8246FC2302, 0x0000000000000000),
        ("reader/vanilla_c1201", 0x18B3DB8B055A76E8, 0x76E9BD82EA9A7D48, 0x7C1874117915B403, 0x0000000000000000),
        ("reader/vanilla_c1301", 0x67D080E7B7AABBB0, 0x31F4A08C0775E0DC, 0x9416C98B47DD18A2, 0xEC245691CF2BE0B7),
        ("reader/vanilla_c1401", 0xCA4068C43F288B41, 0x0F4CD3A793EB256A, 0x209151D08F738DC2, 0xF1DC0C4CA8A06AAD),
        ("reader/vanilla_c1501", 0xBB367850405361A6, 0x3FE9AE0EF84611E4, 0x94771570C2782AE2, 0x6CB91BCA83725789),
        ("reader/vanilla_c1601", 0x6169C80AABB669B0, 0xFA83D81E60ED4F50, 0x60261C1C6EC1FAC4, 0x68D41B01CF732510),
        ("reader/vanilla_c1701", 0x492B5DA5B12E716B, 0x1149C991B363A081, 0x6667169E18BC786F, 0x5F0A322DD4F56E35),
        ("reader/vanilla_c1801", 0xDA54A8719F0A0C24, 0x8749DFD8CEC9D20B, 0x478347ADC85FFD70, 0xF3923007A1DE2A62),
        ("reader/worn", 0xE5D4BFF38D90B301, 0xFC366A233992C3F6, 0x8810754EC508B5B7, 0x313F5E41E74554E3),
        ("reader-builds/flat_larue", 0x67B73F6E5A32A355, 0x6ACA354E83BD0324, 0x46476241EC262786, 0xE571F89FF5FA2E56),
        ("reader-builds/hrbody_chubby", 0x030A9C7D30C8D33A, 0xE0CCC1B9C2C2511C, 0x1B2F7823D9DA9646, 0x72A35BFC887B71E0),
        ("reader-builds/long_skirt", 0x5C9C59C7D2817F96, 0x42ACE406632C4FF9, 0xD95D03DC4068491B, 0xC0359F0C3B5FBC23),
        ("reader-builds/loose_tshirt", 0x94CDD1BFED5FA4B3, 0x68F8D02B15E2CC37, 0x3A3CCA4E814B63E1, 0x624E11D6B5FE358C),
        ("reader-builds/mens_overcoat", 0x1A5D0DF32AE9C383, 0x395D1AF2E16E3949, 0x3FBA37F47547CBB9, 0x729B40D050F2E798),
        ("reader-builds/rue_large", 0x1790C925DCFD68DC, 0x01F79E5496ED92E3, 0xCD6233F46DE1779C, 0xDD34F108DD7F5285),
        ("reader-builds/rue_medium", 0x6CB60C48963BF7D3, 0xDAF6D81A22F90988, 0x549566C77157064A, 0xCD84235DEB4ACE27),
        ("reader-builds/rue_small", 0xBA8AC5703B8E35C4, 0x9B12CD5F25774256, 0x1A4460A4EC81277D, 0xBAE7FC16FBFB7F1F),
        ("reader-builds/tbse_x", 0xDE6BC3942D24C059, 0xB53EE25555A942DF, 0x3EC735BB4E961001, 0xD15EC242738053A2),
        ("reader-builds/twosided_tulle", 0xD034507427CDBACE, 0x7F498CDD00E0FBC6, 0x8EC9F863099AF9CB, 0x3B3FAAA1BCB3C461),
        ("reader-builds/yab_medium", 0x9523A6643DF3AB95, 0x58C49E5A1F34DDA8, 0x78A91598FA3E75AB, 0xC727E77B51C7F0C7),
        ("reader-tops/cotton_kurta", 0xB1DC8A994F3E9049, 0x0BC89CF5A912C051, 0x915CA8C594CFD785, 0x6B4703906360E42E),
        ("reader-tops/cotton_shirt", 0xAA62242B84C6C589, 0x2D51F04973664E2B, 0xC94257BFC6080CA5, 0x01878E2D004202C5),
        ("reader-tops/cotton_tabard", 0x5F9530960C8B2AEE, 0x9DBEEBAB81243860, 0x8B30B2F8AD87D70C, 0xB221C140EC9396A5),
        ("reader-tops/hempen_camise", 0xA031FE5D4EDF5A26, 0x9C23859C0FC62BF4, 0x9161C7770638D648, 0xB52F016182D57682),
        ("reader-tops/velveteen_shirt", 0xAA62242B84C6C589, 0x7FA2F0C1D9D2BBA9, 0xC94257BFC6080CA5, 0x01878E2D004202C5),
        ("reader-tops/woolen_robe", 0x77106FF8DF55F368, 0x88F8B249466C608B, 0xECA00403E0A4B30E, 0x10AF36755F1A8B35),
    ];
}

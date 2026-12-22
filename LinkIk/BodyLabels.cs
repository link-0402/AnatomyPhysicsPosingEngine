using System.Text.RegularExpressions;

namespace LinkIk;

/// <summary>What a mesh is made of, by its material's name. Anything the rules don't know is cloth.</summary>
public enum Cover : byte { Cloth, Skin, Nails, Fur, Hair, Lashes, Eyes, Mouth, Accessory }

/// <summary>Where on the body a vertex is. Belly and Chest are the front, Back is behind both.</summary>
public enum BodyArea : byte {
    None, Head, Ear, Neck, Collar, Shoulder, UpperArm, Forearm, Hand, Chest, Breast, Belly, Back, Hips, Butt, Groin,
    Thigh, Knee, Shin, Foot, Tail, Skirt, Hair,
}

public enum BodySide : byte { Middle, Left, Right }

/// <summary>The names the labels are read from: materials, bones and model paths.</summary>
static partial class BodyLabels {
    [GeneratedRegex(@"^c([0-9]{4})([a-z])([0-9]{4})(?:_[a-z]+)?\.mdl$", RegexOptions.IgnoreCase)]
    private static partial Regex ModelName();
    [GeneratedRegex(@"mt_c([0-9]{4})([abefhtz])[0-9]{4}", RegexOptions.IgnoreCase)]
    private static partial Regex BodyMaterial();

    /// <summary>
    /// The race a game path's model is made for, and its kind: e gear, a accessory, h hair, f face, t tail,
    /// z ears, b body. Null for a name that isn't a person's model.
    /// </summary>
    public static (ushort Race, char Kind, int Set)? Model(string? path) {
        if (path == null) return null;
        var name = ModelName().Match(path[(path.LastIndexOfAny(['/', '\\']) + 1)..]);
        return name.Success ? (ushort.Parse(name.Groups[1].ValueSpan), char.ToLowerInvariant(name.Groups[2].ValueSpan[0]),
            int.Parse(name.Groups[3].ValueSpan)) : null;
    }

    /// <summary>
    /// A face's materials other than fac are its eyes (iri), and brows, lashes and tattoos (etc). A tail is the
    /// Au Ra's skin or fur, ears of their own are skin. Mods name nails, teeth, piercings and fur trims.
    /// </summary>
    public static Cover Of(string material, char modelKind) {
        string name = material[(material.LastIndexOf('/') + 1)..].ToLowerInvariant();
        bool Has(params ReadOnlySpan<string> words) {
            foreach (string word in words)
                if (name.Contains(word)) return true;
            return false;
        }
        if (Has("nail", "tsume", "claw")) return Cover.Nails;
        if (Has("teeth", "tongue")) return Cover.Mouth;
        if (Has("_iri", "eye")) return Cover.Eyes;
        if (Has("_etc")) return Cover.Lashes;
        if (Has("pierc", "accessor")) return Cover.Accessory;
        if (Has("hair", "_hir", "hir_", "pube")) return Cover.Hair;
        if (Has("fur")) return modelKind == 'h' ? Cover.Hair : Cover.Fur;
        var body = BodyMaterial().Match(name);
        if (body.Success)
            switch (name[body.Groups[2].Index]) {
                case 'b' or 'f' or 'z': return Cover.Skin;
                case 't': return body.Groups[1].Value is "1301" or "1401" ? Cover.Skin : Cover.Fur;
                case 'h': return Has("_acc") ? Cover.Accessory : Cover.Hair;
                case 'a': return Cover.Accessory;
                case 'e': return Cover.Cloth;
            }
        return modelKind switch { 'a' => Cover.Accessory, 'h' => Cover.Hair, _ => Cover.Cloth };
    }

    // By the start of a bone's name, the longest match first. A bone none of these fit is labelled as its parent.
    static readonly (string Start, BodyArea Area)[] Starts = [.. new (string, BodyArea)[] {
        ("j_kao", BodyArea.Head), ("j_ago", BodyArea.Head), ("j_f_", BodyArea.Head), ("n_f_", BodyArea.Head),
        ("j_kami", BodyArea.Hair), ("j_ex_h", BodyArea.Hair),
        ("j_mimi", BodyArea.Ear), ("j_zer", BodyArea.Ear), ("n_ear", BodyArea.Ear), ("j_ex_earring", BodyArea.Ear),
        ("j_kubi", BodyArea.Neck),
        ("j_sako", BodyArea.Collar), ("n_hkata", BodyArea.Shoulder), ("n_kataarmor", BodyArea.Shoulder),
        ("j_ude_a", BodyArea.UpperArm), ("iv_nitoukin", BodyArea.UpperArm),
        ("j_ude_b", BodyArea.Forearm), ("n_hhiji", BodyArea.Forearm), ("n_hijisoubi", BodyArea.Forearm), ("n_hte", BodyArea.Forearm),
        ("j_te", BodyArea.Hand), ("j_oya", BodyArea.Hand), ("j_hito", BodyArea.Hand), ("j_naka", BodyArea.Hand),
        ("j_kusu", BodyArea.Hand), ("j_ko_", BodyArea.Hand), ("iv_oya", BodyArea.Hand), ("iv_hito", BodyArea.Hand),
        ("iv_naka", BodyArea.Hand), ("iv_kusu", BodyArea.Hand), ("iv_ko_", BodyArea.Hand),
        ("j_sebo_c", BodyArea.Chest), ("j_sebo_b", BodyArea.Chest), ("iv_kyokin", BodyArea.Chest),
        ("j_mune", BodyArea.Breast), ("iv_c_mune", BodyArea.Breast), ("nf_nipple", BodyArea.Breast), ("ya_mune", BodyArea.Breast),
        ("j_sebo_a", BodyArea.Belly), ("iv_fukubu", BodyArea.Belly), ("ya_fukubu", BodyArea.Belly),
        ("j_kosi", BodyArea.Hips), ("n_hara", BodyArea.Hips), ("iv_shiri", BodyArea.Butt), ("ya_shiri", BodyArea.Butt), ("nf_iv_shiri", BodyArea.Butt),
        ("iv_ochinko", BodyArea.Groin), ("iv_funyachin", BodyArea.Groin), ("iv_kougan", BodyArea.Groin), ("iv_kintama", BodyArea.Groin),
        ("iv_kuritto", BodyArea.Groin), ("iv_inshin", BodyArea.Groin), ("iv_omanko", BodyArea.Groin), ("iv_koumon", BodyArea.Groin),
        ("nf_iv_funyachin", BodyArea.Groin), ("nf_iv_kintama", BodyArea.Groin), ("nf_labia", BodyArea.Groin),
        ("nf_clitoris", BodyArea.Groin), ("nf_bulge", BodyArea.Groin),
        ("j_asi_a", BodyArea.Thigh), ("iv_daitai", BodyArea.Thigh), ("ya_daitai", BodyArea.Thigh), ("nf_iv_daitai", BodyArea.Thigh),
        ("j_asi_b", BodyArea.Knee), ("n_hizasoubi", BodyArea.Knee), ("j_asi_c", BodyArea.Shin),
        ("j_asi_d", BodyArea.Foot), ("j_asi_e", BodyArea.Foot), ("iv_asi_", BodyArea.Foot),
        ("j_sk_", BodyArea.Skirt), ("n_sippo", BodyArea.Tail), ("j_sippo", BodyArea.Tail),
    }.OrderByDescending(s => s.Item1.Length)];

    // A piece of gear can have bones of its own that copy the body's (nf_shrt_j_mune_l).
    static readonly string[] Copies = ["nf_bra_", "nf_glv_", "nf_hlm_", "nf_pant_", "nf_pnty_", "nf_sho_", "nf_shrt_", "nf_skrt_"];

    /// <summary>A bone's area, None if its name says none.</summary>
    public static BodyArea Area(string bone) {
        foreach (string copy in Copies)
            if (bone.StartsWith(copy, StringComparison.Ordinal)) { bone = bone[copy.Length..]; break; }
        foreach (var (start, area) in Starts)
            if (bone.StartsWith(start, StringComparison.Ordinal)) return area;
        return BodyArea.None;
    }

    public static BodySide Side(string bone) => bone.EndsWith("_l", StringComparison.Ordinal) ? BodySide.Left :
        bone.EndsWith("_r", StringComparison.Ordinal) ? BodySide.Right : BodySide.Middle;
}

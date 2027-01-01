using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace Ape.Holding;

/// <summary>
/// Something to hold: a neck or a forearm. A flattened pipe along <paramref name="Up"/>, <paramref name="Wide"/> to each side and
/// as far to the <paramref name="Ahead"/> of its line as <paramref name="Fore"/>, to the back of it as <paramref name="Back"/>.
/// </summary>
public readonly record struct Tube(Vector3 At, Vector3 Up, Vector3 Ahead, float Wide, float Fore, float Back)
{
    private Vector3 Left => Vector3.Cross(Up, Ahead);

    private float Middle => (Fore - Back) / 2;

    private float Deep => (Fore + Back) / 2;

    /// <summary>
    /// The necks of the game's own bodies a third of the way up, measured on their models (metres, size 1): to the front of the
    /// neck's bone, to the side, to the back.
    /// </summary>
    public static (float Fore, float Wide, float Back) Neck(ushort race) => race switch
    {
        101 or 301 or 701 or 1301 or 1701 => (0.044f, 0.044f, 0.070f),
        501 => (0.047f, 0.044f, 0.064f),
        601 => (0.039f, 0.037f, 0.057f),
        801 or 1401 => (0.034f, 0.033f, 0.051f),
        901 => (0.094f, 0.086f, 0.111f),
        1001 or 1601 => (0.046f, 0.043f, 0.063f),
        1501 => (0.100f, 0.098f, 0.115f),
        _ => (0.034f, 0.037f, 0.056f),
    };

    /// <summary>A spot on it: degrees round from the front (+ is its own left), metres up from its middle; and which way is out there.</summary>
    public (Vector3 At, Vector3 Out) On(float degrees, float up)
    {
        var (sin, cos) = MathF.SinCos(degrees * MathF.PI / 180);
        var far = 1 / MathF.Sqrt((sin * sin / (Wide * Wide)) + (cos * cos / (Deep * Deep)));
        var normal = Vector2.Normalize(new Vector2(sin / (Wide * Wide), cos / (Deep * Deep)));
        return (At + (Up * up) + (Left * sin * far) + (Ahead * ((cos * far) + Middle)), (Left * normal.X) + (Ahead * normal.Y));
    }

    /// <summary>How far a point is off its surface; below 0 inside.</summary>
    public float Off(Vector3 point)
    {
        var p = point - At;
        var (x, z) = (Vector3.Dot(p, Left), Vector3.Dot(p, Ahead) - Middle);
        var far = MathF.Sqrt((x * x) + (z * z));
        if (far < 1e-5f)
        {
            return -MathF.Min(Wide, Deep);
        }

        return far - (1 / MathF.Sqrt((x * x / (far * far * Wide * Wide)) + (z * z / (far * far * Deep * Deep))));
    }

    /// <summary>The same thing as another space has it.</summary>
    public Tube To(Rig from, Rig to)
    {
        var size = from.Scale / to.Scale;
        return new(to.Local(from.World(At)), to.LocalWay(from.WorldWay(Up)), to.LocalWay(from.WorldWay(Ahead)), Wide * size, Fore * size, Back * size);
    }
}

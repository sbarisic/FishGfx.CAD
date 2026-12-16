using System.Globalization;

namespace FishGfx.EngineSim.Core;

public interface ILiftProfile
{
    // Returns mm, mm/rad and mm/rad² with respect to crank angle.
    Motion At(double degrees);
}

public readonly record struct Motion(double Lift, double Slope, double Curvature);

public sealed record Cam : ILiftProfile
{
    public double Open { get; set; } = -30;
    public double Peak { get; set; } = 110;
    public double Close { get; set; } = 250;
    public double Lift { get; set; } = 10;
    public double Advance { get; set; }
    public double RiseShape { get; set; }
    public double FallShape { get; set; }
    public Sample[]? Samples { get; set; }
    public double SmoothDegrees { get; set; } = 2;

    public void Validate()
    {
        if (Samples != null) Curves.Check(Samples, true);
        else if (Lift <= 0 || Lift > 100 || CycleSolver.Wrap(Peak - Open) <= 0 ||
            CycleSolver.Wrap(Peak - Open) >= CycleSolver.Wrap(Close - Open) ||
            Math.Abs(RiseShape) > .95 || Math.Abs(FallShape) > .95)
            throw new InvalidDataException("Peak must be between open and close. Shape range is -0.95 to 0.95.");
        if (SmoothDegrees is < .1 or > 30) throw new InvalidDataException("Use a smoothing radius from 0.1 to 30 degrees.");
    }

    public Motion At(double degrees)
    {
        double angle = degrees + Advance;
        if (Samples != null) return Imported(angle);
        double t = CycleSolver.Wrap(angle - Open);
        double span = CycleSolver.Wrap(Close - Open);
        double peak = CycleSolver.Wrap(Peak - Open);
        if (t >= span) return default;
        bool rising = t < peak;
        double width = rising ? peak : span - peak;
        double x = (rising ? t : span - t) / width;
        // A monotone time warp adjusts each flank without breaking zero endpoint acceleration.
        double k = rising ? RiseShape : FallShape;
        double u = x + k * x * (1 - x);
        double du = 1 + k * (1 - 2 * x);
        double d1 = 30 * u * u * (1 - u) * (1 - u);
        double d2 = 60 * u * (1 - u) * (1 - 2 * u);
        double scale = (rising ? 1 : -1) * 180 / (Math.PI * width);
        return new(Lift * u * u * u * (10 + u * (-15 + 6 * u)),
            Lift * d1 * du * scale, Lift * (d2 * du * du - 2 * k * d1) * scale * scale);
    }

    private Motion Imported(double angle)
    {
        // Keep exact interpolated lift. Fit a local quadratic to five evenly spaced
        // samples for noise-resistant first and second derivatives.
        double h = SmoothDegrees / 2;
        double a = Interpolate(angle - 2 * h), b = Interpolate(angle - h), c = Interpolate(angle);
        double d = Interpolate(angle + h), e = Interpolate(angle + 2 * h);
        double r = h * Math.PI / 180;
        return new(c, (2 * (e - a) + d - b) / (10 * r), (2 * (a + e) - b - d - 2 * c) / (7 * r * r));
    }

    private double Interpolate(double angle)
    {
        var p = Samples!;
        int n = p.Length;
        angle = CycleSolver.Wrap(angle - p[0].X) + p[0].X;
        int i = angle >= p[^1].X ? n - 1 : Curves.Segment(p, angle);
        Sample Point(int j) => j < 0 ? new(p[^1].X - 720, p[^1].Y)
            : j >= n ? new(p[j - n].X + 720, p[j - n].Y) : p[j];
        double Tangent(int j)
        {
            var l = Point(j - 1);
            var m = Point(j);
            var r = Point(j + 1);
            double a = (m.Y - l.Y) / (m.X - l.X), b = (r.Y - m.Y) / (r.X - m.X);
            return a * b <= 0 ? 0 : 2 * a * b / (a + b);
        }
        var left = p[i];
        var right = Point(i + 1);
        double w = right.X - left.X, u = (angle - left.X) / w;
        return left.Y + (right.Y - left.Y) * u * u * (3 - 2 * u)
            + w * u * (1 - u) * ((1 - u) * Tangent(i) - u * Tangent(i + 1));
    }
}

public static class Curves
{
    public static int Segment(Sample[] p, double x)
    {
        int lo = 0, hi = p.Length - 1;
        while (hi - lo > 1)
        {
            int m = (lo + hi) / 2;
            if (p[m].X <= x) lo = m;
            else hi = m;
        }
        return lo;
    }

    public static Sample[] Read(string path, bool cam)
    {
        string header = cam ? "crank_deg,lift_mm" : "height_mm,force_n";
        using var rows = File.ReadLines(path).GetEnumerator();
        if (!rows.MoveNext() || !header.Equals(rows.Current.Trim(), StringComparison.OrdinalIgnoreCase))
            throw new InvalidDataException("Expected CSV header " + header);
        List<Sample> samples = [];
        while (rows.MoveNext())
        {
            if (string.IsNullOrWhiteSpace(rows.Current)) continue;
            var cells = rows.Current.Split(',');
            if (cells.Length != 2) throw new InvalidDataException("Expected two columns.");
            samples.Add(new(double.Parse(cells[0], NumberStyles.Float, CultureInfo.InvariantCulture),
                double.Parse(cells[1], NumberStyles.Float, CultureInfo.InvariantCulture)));
        }
        if (!cam) samples.Sort((a, b) => a.X.CompareTo(b.X));
        if (cam && samples.Count >= 2 && samples[^1].X == 720 && samples[0].X == 0 && samples[^1].Y == samples[0].Y)
            samples.RemoveAt(samples.Count - 1);
        Sample[] data = samples.ToArray();
        Check(data, cam);
        return data;
    }

    public static void Check(Sample[] data, bool cam)
    {
        if (data.Length < (cam ? 3 : 2)) throw new InvalidDataException("Too few curve samples.");
        for (int i = 0; i < data.Length; i++)
        {
            var (x, y) = data[i];
            if (!double.IsFinite(x) || !double.IsFinite(y) || x < 0 || y < 0 ||
                (cam && (x >= 720 || y > 100)) || (!cam && x == 0) ||
                (i > 0 && (x <= data[i - 1].X || (!cam && y > data[i - 1].Y))))
                throw new InvalidDataException(cam ? "Use increasing crank angles in [0,720) and positive or zero lift."
                    : "Use unique positive heights and non-increasing, nonnegative forces.");
        }
    }
}

namespace FishGfx.EngineSim.Core;

// retainer_and_spring_dimensions.md, 2026-12-16. A-E are diameters, F-H share the top datum.
public record Retainer(double A, double B, double C, double D, double E, double F, double G, double H,
    double Root, double Rim, double LocatorEdge, double BossRoot, double BossEdge, double Volume)
{
    public static readonly Retainer Original = new(9, 7, 5.4, 15.9, 21.6, 2.4, 5, 6.5, 1, 1, 0, 1, 0, 1278.3);
    public static readonly Retainer Replacement = new(9, 7.196, 5.6, 16.9, 21.6, 2.4, 5, 6.5, .05, .5, 1, 1, .4, 1338.8);
    public double BearingWidth => (E - D) / 2 - Rim - Root;
    public double Taper => Math.Atan((B - C) / (2 * H)) * 180 / Math.PI;

    // Right half-section, from the top bore to the lower bore, in mm.
    public (double X, double Y)[] Section()
    {
        List<(double, double)> p = [(B / 2, 0), (E / 2, 0)];
        void Arc(double x, double y, double r, double start, double end, int n = 16)
        {
            for (int i = 0; i <= n; i++)
            {
                double angle = (start + (end - start) * i / n) * Math.PI / 180;
                p.Add((x + r * Math.Cos(angle), y + r * Math.Sin(angle)));
            }
        }
        Arc(E / 2 - Rim, F - Rim, Rim, 0, 90, this == Original ? 1 : 16);
        Arc(D / 2 + Root, F + Root, Root, -90, -180);
        Arc(D / 2 - LocatorEdge, G - LocatorEdge, LocatorEdge, 0, 90);
        Arc(A / 2 + BossRoot, G + BossRoot, BossRoot, -90, -180);
        Arc(A / 2 - BossEdge, H - BossEdge, BossEdge, 0, 90);
        p.Add((C / 2, H));
        return p.Distinct().ToArray();
    }
}

public record Spring(double Free, double Id, double Wire)
{
    public static readonly Spring Original = new(42.7, 16.4, 3.7);
    public static readonly Spring Dbilas = new(45.7, 17.1, 3.8);
    public double Od => Id + 2 * Wire;
}

public readonly record struct Sample(double X, double Y);
public interface ISpringForceModel
{
    double? Load(double height);
}

public sealed record ValveAssembly : ISpringForceModel
{
    public bool Replacement { get; set; }
    public bool Dbilas { get; set; }
    public bool Locator { get; set; } = true;
    public double Offset { get; set; }
    public double? MeasuredHeight { get; set; }
    public double? Rate { get; set; }
    public Sample[]? Loads { get; set; }
    public double? BindHeight { get; set; }
    public double? SealGap { get; set; }
    public double? GuideGap { get; set; }
    public double? ValveGrams { get; set; }
    public double? ColletGrams { get; set; }
    public double? RetainerGrams { get; set; }
    public double? Density { get; set; }
    public double? SpringGrams { get; set; }
    public double SpringFraction { get; set; } = 1.0 / 3;
    public double FollowerGrams { get; set; }
    public double? MinBind { get; set; }
    public double? MinGap { get; set; }
    public double? MinRadial { get; set; }

    public Retainer Part => Replacement ? Retainer.Replacement : Retainer.Original;
    public Spring Coil => Dbilas ? Spring.Dbilas : Spring.Original;
    public double LowerSeat => 36.5 - (Locator ? 1.2 : 0);
    public double Installed => MeasuredHeight ?? (LowerSeat - 3.9 - Part.F - Offset);
    public double TipToTop => LowerSeat - Installed - Part.F;
    public string Seating => MeasuredHeight != null ? "measured" : Replacement || Offset != 0 ? "assumed" : "estimated";
    public double Radial => (Coil.Id - Part.D) / 2;
    public double RootGap => Radial - Part.Root;
    public double? RetainerMass => RetainerGrams ?? Density * Part.Volume / 1000;
    public double? EffectiveMass => ValveGrams + RetainerMass + ColletGrams + SpringGrams * SpringFraction + FollowerGrams;

    public double? Load(double height)
    {
        if (height <= 0 || height <= BindHeight) return null;
        if (height >= Coil.Free) return 0;
        if (Loads == null) return Rate * (Coil.Free - height);
        if (height < Loads[0].X || height > Loads[^1].X) return null;
        int i = Curves.Segment(Loads, height);
        var (x, y) = Loads[i];
        return y + (Loads[i + 1].Y - y) * (height - x) / (Loads[i + 1].X - x);
    }

    public void Validate()
    {
        if (Installed <= 0 || TipToTop < 0 || Installed > Coil.Free)
            throw new InvalidDataException("Check seating. The closed spring must fit between the tip and lower seat.");
        if (Rate <= 0 || Density <= 0 || SpringFraction is < 0 or > 1 || BindHeight <= 0 ||
            ValveGrams <= 0 || ColletGrams <= 0 || RetainerGrams <= 0 || SpringGrams <= 0 ||
            FollowerGrams < 0 || MinBind < 0 || MinGap < 0 || MinRadial < 0 || GuideGap < 0 || SealGap < 0)
            throw new InvalidDataException("Check masses, rate, spring fraction and clearances.");
        if (Loads != null) Curves.Check(Loads, false);
    }
}

public sealed record ValvePair
{
    public Cam Cam { get; set; } = new();
    public ValveAssembly A { get; set; } = new();
    public ValveAssembly B { get; set; } = new() { Replacement = true, Dbilas = true };
    public double? Inclination { get; set; } = 0;
    public double? ClosedDeckGap { get; set; }
    public double? PocketDepth { get; set; } = 0;
    public double? PocketWidth { get; set; }
    public double PocketCenter { get; set; }
    public double? HeadDiameter { get; set; }
    public double? ValveLength { get; set; }
    public double? StemDiameter { get; set; }
    public double? GuideLength { get; set; }

    // Axial travel until the first contact in a section through the valve and a
    // rectangular relief. Positive local X is the horizontal direction of opening.
    public double? TravelLimit(double drop)
    {
        if (ClosedDeckGap is not double gap || Inclination is not double angle || PocketDepth is not double depth) return null;
        double radians = angle * Math.PI / 180;
        double sin = Math.Sin(radians), cos = Math.Cos(radians);
        double crown = (drop + gap) / cos;
        double floor = crown + depth / cos;
        if (depth == 0 || PocketWidth == null) return floor;
        if (HeadDiameter == null) return null;

        double r = HeadDiameter.Value / 2;
        double left = PocketCenter - PocketWidth.Value / 2, right = left + PocketWidth.Value;
        double firstX = crown * sin - r * cos;
        if (firstX <= left || firstX >= right) return crown;
        if (sin == 0) return r >= right ? crown : floor;

        // At the instant the lowest corner reaches deck level, the valve face
        // then sweeps along that level by 1/sin(a) per mm of axial displacement.
        // Once the upper corner is below deck, it travels sideways at sin(a).
        double across = right - firstX;
        double toWall = across <= 2 * r / cos ? across * sin : (across - 2 * r * cos) / sin;
        return Math.Min(floor, crown + toWall);
    }
}

public sealed record EngineConfiguration
{
    public int Version { get; set; } = 1;
    public bool Demo { get; set; }
    public double Rpm { get; set; } = 3500;
    public double Threshold { get; set; } = .1;
    public double SweepFrom { get; set; } = 1000;
    public double SweepTo { get; set; } = 9000;
    public ValvePair Intake { get; set; } = new();
    public ValvePair Exhaust { get; set; } = new() { Cam = new() { Open = 470, Peak = 610, Close = 750 } };
    public double Stroke { get; set; } = 80;
    public double Rod { get; set; } = 140;
    public InlineFour? Engine { get; set; }

    public static EngineConfiguration Example()
    {
        var config = new EngineConfiguration { Demo = true };
        foreach (var p in new[] { config.Intake, config.Exhaust })
        {
            p.ClosedDeckGap = 1.5;
            p.PocketDepth = 2;
            p.PocketWidth = 29;
            p.HeadDiameter = 25;
            p.Inclination = 12;
        }
        foreach (ValveAssembly v in new[] { config.Intake.A, config.Intake.B, config.Exhaust.A, config.Exhaust.B })
        {
            v.Rate = v.Dbilas ? 17 : 15;
            v.ValveGrams = 42;
            v.ColletGrams = 2;
            v.Density = v.Replacement ? 4.43 : 7.85;
            v.SpringGrams = 38;
            v.FollowerGrams = 12;
            v.BindHeight = 17;
            v.SealGap = 12;
            v.GuideGap = 14;
        }
        return config;
    }

    public void Validate()
    {
        if (Version != 1 || Intake == null || Exhaust == null) throw new InvalidDataException("Unsupported project.");
        Engine?.Validate();
        if (Rpm is <= 0 or > 100000 || SweepFrom <= 0 || SweepTo <= SweepFrom || SweepTo > 100000 ||
            Threshold < 0 || Stroke <= 0 || Rod <= Stroke / 2)
            throw new InvalidDataException("Check RPM, sweep range, threshold and crank geometry.");
        foreach (var p in new[] { Intake, Exhaust })
        {
            if (p.A == null || p.B == null || p.Cam == null || p.Inclination is < 0 or >= 90 || p.PocketDepth < 0 ||
                p.PocketWidth <= 0 || p.HeadDiameter <= 0 || p.GuideLength <= 0 ||
                p.ValveLength <= 10 || p.StemDiameter <= 0 || p.StemDiameter >= p.HeadDiameter)
                throw new InvalidDataException("Invalid valve setup or angle.");
            p.A.Validate();
            p.B.Validate();
            p.Cam.Validate();
        }
    }
}

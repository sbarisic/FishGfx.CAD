namespace FishGfx.EngineSim.Core;

// Per-cylinder geometry in mm. The compression ratio supplies the total clearance
// volume, including the dish, gasket, pockets and chamber exactly once.
public sealed record InlineFour(
    double Bore, double CompressionRatio, double PistonDiameter, double CompressionHeight,
    double PistonHeight, double PinDiameter, double DishDiameter, double DishDepth,
    double CrankPinDiameter, double MainDiameter)
{
    public double SweptCc(double stroke) => Math.PI * Bore * Bore * stroke / 4000;
    public double VolumeCc(double stroke, double drop) =>
        SweptCc(stroke) / (CompressionRatio - 1) + Math.PI * Bore * Bore * drop / 4000;

    // Reference is cylinder 1 overlap TDC. Successive cylinders follow 180° apart.
    public static double LocalCrank(int cylinder, double crank) => CycleSolver.Wrap(crank - (cylinder switch
    {
        1 => 0, 3 => 180, 4 => 360, 2 => 540,
        _ => throw new ArgumentOutOfRangeException(nameof(cylinder))
    }));

    public void Validate()
    {
        if (Bore <= 0 || CompressionRatio <= 1 || PistonDiameter <= 0 || PistonDiameter > Bore ||
            PinDiameter <= 0 || CompressionHeight <= PinDiameter / 2 || PistonHeight <= CompressionHeight + PinDiameter / 2 ||
            DishDepth < 0 || DishDiameter < 0 || DishDiameter > PistonDiameter || DishDepth >= CompressionHeight - PinDiameter / 2 ||
            CrankPinDiameter <= 0 || MainDiameter <= 0)
            throw new InvalidDataException("Check bore, piston, pin, dish, journal dimensions and compression ratio.");
    }
}

public static class A14Net
{
    // Astra J LUJ service dimensions, nominal journal and stem midpoints,
    // Nüral 87-437400-00 replacement piston. See README for the individual sources.
    public static EngineConfiguration Create() => new()
    {
        Engine = new(72.5, 9.5, 72.46, 25.87, 44.18, 18, 54.78, 2.90, 42.979, 50.0105),
        Stroke = 82.6,
        Rod = 130.3,
        Threshold = CheckingLift,
        Intake = new()
        {
            HeadDiameter = 28, ValveLength = 92.9, StemDiameter = 4.9575, GuideLength = 39,
            Inclination = null, PocketDepth = null, Cam = ApproximateCam(8.382, 180, 110)
        },
        Exhaust = new()
        {
            HeadDiameter = 25, ValveLength = 92.7, StemDiameter = 4.9375, GuideLength = 39,
            Inclination = null, PocketDepth = null, Cam = ApproximateCam(6.2738, 165, 610)
        }
    };

    const double CheckingLift = 1.27;

    // Reported durations are at 0.050 inch of valve lift, not seat to seat.
    // Invert the generated symmetric ramp to fit that duration. Phase is illustrative.
    private static Cam ApproximateCam(double lift, double duration, double peak)
    {
        var ramp = new Cam { Open = 0, Peak = 1, Close = 2, Lift = lift };
        double lo = 0, hi = 1;
        for (int i = 0; i < 48; i++)
        {
            double mid = (lo + hi) / 2;
            if (ramp.At(mid).Lift < CheckingLift) lo = mid;
            else hi = mid;
        }
        double half = duration / (2 * (1 - (lo + hi) / 2));
        return new Cam { Open = peak - half, Peak = peak, Close = peak + half, Lift = lift };
    }
}

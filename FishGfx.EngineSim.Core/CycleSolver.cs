namespace FishGfx.EngineSim.Core;

public readonly record struct ValveState(double Lift, double Height, double Compression,
    double Velocity, double Acceleration, double? SpringN, double? InertiaN, double? RetainerN,
    double? RequiredN, double? BindGap, double? SealGap, double? GuideGap, double? PistonGap)
{
    public bool ContactRisk => RequiredN < 0;
    public bool Interference => Height <= 0 || BindGap <= 0 || SealGap <= 0 || GuideGap <= 0 || PistonGap <= 0;
}

public readonly record struct PistonState(double Drop, double Velocity);
public readonly record struct Timing(double? Open, double? Close, double Duration, int Events);
public readonly record struct SweepPoint(double Rpm, double? Minimum, double? Maximum);
public sealed record Trace(ValveState[] States, Timing Timing, SweepPoint[] Sweep)
{
    public ValveState At(double degrees) => States[CycleSolver.Index(degrees)];
    public double PeakLift { get; } = States.Max(s => s.Lift);
    public double PeakAcceleration { get; } = States.Max(s => Math.Abs(s.Acceleration));
    public double? MinPiston { get; } = States.Min(s => s.PistonGap);
    public bool Interference { get; } = States.Any(s => s.Interference);
    public double? PeakSpring { get; } = States.All(s => s.SpringN.HasValue) ? States.Max(s => s.SpringN) : null;
    public double? MinContact { get; } = States.All(s => s.Lift == 0 || s.RequiredN.HasValue) ? States.Min(s => s.RequiredN) : null;
    public bool Risk { get; } = States.Any(s => s.ContactRisk);
}

public sealed record Cycle(Trace[] Traces, PistonState[] Piston, double Overlap)
{
    public double Milliseconds(double degrees, double rpm) => degrees * 1000 / (6 * rpm);
}

public static class CycleSolver
{
    public const int Count = 7200;
    public static double Wrap(double angle) => (angle % 720 + 720) % 720;
    public static int Index(double angle) => (int)Math.Round(Wrap(angle) * 10) % Count;

    public static PistonState PistonAt(EngineConfiguration c, double degrees)
    {
        double a = degrees * Math.PI / 180, r = c.Stroke / 2;
        double x = r * Math.Sin(a), y = Math.Sqrt(c.Rod * c.Rod - x * x);
        return new(r * (1 - Math.Cos(a)) + c.Rod - y, x * (1 + r * Math.Cos(a) / y) * c.Rpm * Math.PI / 30000);
    }

    public static ValveState Evaluate(ValveAssembly v, double lift, double? pistonGap = null,
        double velocity = 0, double acceleration = 0)
    {
        double height = v.Installed - lift;
        double? spring = v.Load(height), inertia = v.EffectiveMass * acceleration / 1000;
        // A seated valve is supported by its seat. Base-circle follower force is unknown.
        return new(lift, height, v.Coil.Free - height, velocity, acceleration, spring, inertia,
            v.RetainerMass * acceleration / 1000, lift > 0 ? spring + inertia : null,
            height - v.BindHeight, v.SealGap - lift, v.GuideGap - lift, pistonGap);
    }

    public static Cycle Solve(EngineConfiguration c)
    {
        c.Validate();
        double omega = c.Rpm * Math.PI / 30;
        var piston = new PistonState[Count];
        for (int i = 0; i < Count; i++) piston[i] = PistonAt(c, i / 10.0);
        List<Trace> traces = [];
        foreach (ValvePair pair in new[] { c.Intake, c.Exhaust })
        {
            var a = new ValveState[Count];
            var b = new ValveState[Count];
            for (int i = 0; i < Count; i++)
            {
                var m = pair.Cam.At(i / 10.0);
                double speed = m.Slope * omega / 1000, accel = m.Curvature * omega * omega / 1000;
                double? gap = pair.TravelLimit(piston[i].Drop) - m.Lift;
                a[i] = Evaluate(pair.A, m.Lift, gap, speed, accel);
                b[i] = Evaluate(pair.B, m.Lift, gap, speed, accel);
            }
            var timing = Events(a, c.Threshold);
            traces.Add(new(a, timing, Sweep(a, c)));
            traces.Add(new(b, timing, Sweep(b, c)));
        }
        double overlap = 0;
        for (int i = 0; i < Count; i++)
        {
            var intake = OpenInterval(traces[0].States, i, c.Threshold);
            var exhaust = OpenInterval(traces[2].States, i, c.Threshold);
            overlap += Math.Max(0, Math.Min(intake.End, exhaust.End) - Math.Max(intake.Start, exhaust.Start));
        }
        return new(traces.ToArray(), piston, Math.Round(overlap / 10, 6));
    }

    // Interpolate at the checking height so exact sample hits on both flanks
    // do not add or remove a full 0.1 degree from the measured event.
    private static (double Start, double End) OpenInterval(ValveState[] states, int i, double threshold)
    {
        double a = states[i].Lift, b = states[(i + 1) % Count].Lift;
        if (a <= threshold && b <= threshold) return (0, 0);
        if (a > threshold && b > threshold) return (0, 1);
        double crossing = (threshold - a) / (b - a);
        return a > threshold ? (0, crossing) : (crossing, 1);
    }

    private static Timing Events(ValveState[] states, double threshold)
    {
        double duration = 0;
        int events = 0;
        double? open = null, close = null;
        for (int i = 0; i < Count; i++)
        {
            var interval = OpenInterval(states, i, threshold);
            duration += interval.End - interval.Start;
            bool now = states[i].Lift > threshold, next = states[(i + 1) % Count].Lift > threshold;
            if (!now && next) { open ??= Wrap(Math.Round((i + interval.Start) / 10, 6)); events++; }
            if (now && !next) close ??= Wrap(Math.Round((i + interval.End) / 10, 6));
        }
        return new(events == 1 ? open : null, events == 1 ? close : null, Math.Round(duration / 10, 6), events);
    }

    private static SweepPoint[] Sweep(ValveState[] states, EngineConfiguration c)
    {
        // For prescribed motion at constant RPM, only the inertia term scales with RPM².
        if (states.Any(s => s.Lift > 0 && !s.RequiredN.HasValue) || !states.Any(s => s.Lift > 0)) return [];
        var points = new SweepPoint[81];
        for (int j = 0; j < points.Length; j++)
        {
            double rpm = c.SweepFrom + (c.SweepTo - c.SweepFrom) * j / (points.Length - 1);
            double scale = Math.Pow(rpm / c.Rpm, 2), min = double.MaxValue, max = double.MinValue;
            foreach (ref readonly var s in states.AsSpan())
            {
                if (s.Lift <= 0) continue;
                double n = s.SpringN!.Value + s.InertiaN!.Value * scale;
                min = Math.Min(min, n);
                max = Math.Max(max, n);
            }
            points[j] = new(rpm, min, max);
        }
        return points;
    }
}

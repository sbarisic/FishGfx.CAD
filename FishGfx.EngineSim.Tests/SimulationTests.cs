using FishGfx.EngineSim.Core;
using System.Globalization;
using Xunit;

namespace FishGfx.EngineSim.Tests;

public class SimulationTests
{
    [Theory]
    [InlineData(28.5, false, 14.2, 24.2)]
    [InlineData(28.5, true, 17.2, 27.2)]
    [InlineData(29, false, 13.7, 23.7)]
    [InlineData(29, true, 16.7, 26.7)]
    [InlineData(30.2, false, 12.5, 22.5)]
    [InlineData(30.2, true, 15.5, 25.5)]
    public void Compression(double height, bool dbilas, double closed, double lifted)
    {
        var v = new ValveAssembly { MeasuredHeight = height, Dbilas = dbilas };
        Assert.Equal(closed, CycleSolver.Evaluate(v, 0).Compression, 9);
        Assert.Equal(lifted, CycleSolver.Evaluate(v, 10).Compression, 9);
    }

    [Fact]
    public void MeasuredSeatOverridesWhatIf()
    {
        var v = new ValveAssembly();
        Assert.Equal(29, v.Installed, 9);
        Assert.Equal(30.2, (v with { Locator = false }).Installed, 9);
        v = new ValvePair().B;
        Assert.Equal("assumed", v.Seating);
        Assert.Equal(.1, v.Radial, 9);
        Assert.Equal(.05, v.RootGap, 9);
        Assert.Equal(1.8, v.Part.BearingWidth, 9);
        v.Offset = .5;
        Assert.Equal(28.5, v.Installed, 9);
        v.MeasuredHeight = 28;
        Assert.Equal(4.9, v.TipToTop, 9);
        Assert.Equal("measured", v.Seating);
    }

    [Fact]
    public void RevolvedSectionsMatchCadVolumes()
    {
        foreach (var r in new[] { Retainer.Original, Retainer.Replacement })
        {
            var profile = r.Section();
            double volume = 0;
            for (int i = 0; i < profile.Length; i++)
            {
                var a = profile[i];
                var b = profile[(i + 1) % profile.Length];
                volume += Math.PI * (b.Y - a.Y) * (a.X * a.X + a.X * b.X + b.X * b.X) / 3;
            }
            Assert.InRange(Math.Abs(volume - r.Volume), 0, .25);
        }
    }

    [Fact]
    public void VvtShiftsOnlyOneBankAndWraps()
    {
        var c = new EngineConfiguration();
        var baseline = CycleSolver.Solve(c);
        c.Intake.Cam.Advance = 20;
        var shifted = CycleSolver.Solve(c);
        var a = baseline.Traces[0];
        var b = shifted.Traces[0];
        Assert.Equal(a.At(10), a.At(730));
        Assert.Equal(a.At(10), b.At(-10));
        Assert.Equal(a.Timing.Duration, b.Timing.Duration);
        Assert.Equal(a.Timing.Open!.Value - 20, b.Timing.Open!.Value, 6);
        Assert.Equal(baseline.Overlap + 20, shifted.Overlap, 6);
        Assert.Equal(baseline.Traces[2].Timing, shifted.Traces[2].Timing);
        Assert.Equal(10, b.PeakLift, 8);
        Assert.Equal(20, shifted.Milliseconds(720, 6000), 9);
        Assert.Equal(0, CycleSolver.Index(720));
    }

    [Fact]
    public void DerivativesMatchFiniteDifferences()
    {
        var cam = new Cam { RiseShape = .7, FallShape = -.4 };
        foreach (double x in new[] { 0, 40, 100, 145, 210 })
        {
            double h = .001;
            double rad = h * Math.PI / 180;
            var l = cam.At(x - h);
            var r = cam.At(x + h);
            Assert.Equal(cam.At(x).Slope, (r.Lift - l.Lift) / (2 * rad), 5);
            Assert.Equal(cam.At(x).Curvature, (r.Slope - l.Slope) / (2 * rad), 5);
        }
    }

    [Fact]
    public void InertiaAndContactScaleWithRpmAndMass()
    {
        var c = EngineConfiguration.Example();
        var baseline = CycleSolver.Solve(c);
        var s = baseline.Traces[0].At(80);
        c.Rpm *= 2;
        var faster = CycleSolver.Solve(c).Traces[0].At(80);
        Assert.Equal(s.Velocity * 2, faster.Velocity, 9);
        Assert.Equal(s.Acceleration * 4, faster.Acceleration, 9);
        Assert.Equal(s.SpringN, faster.SpringN);
        Assert.Equal(s.InertiaN * 4, faster.InertiaN);
        c.Intake.A.RetainerGrams = 25;
        var heavier = CycleSolver.Solve(c).Traces[0].At(80);
        Assert.Equal(faster.SpringN, heavier.SpringN);
        Assert.True(heavier.RequiredN < faster.RequiredN);
        Assert.True(heavier.ContactRisk);
        Assert.Null(baseline.Traces[0].At(450).RequiredN);
        var point = baseline.Traces[0].Sweep.Single(p => p.Rpm == 3500);
        Assert.Equal(baseline.Traces[0].MinContact, point.Minimum);
    }

    [Fact]
    public void MissingInputsStayUnknownAndInvalidGeometryIsRejected()
    {
        var c = new EngineConfiguration();
        var s = CycleSolver.Solve(c).Traces[1].At(75);
        Assert.Null(s.SpringN);
        Assert.Null(s.RequiredN);
        Assert.Null(s.BindGap);
        Assert.Null(s.SealGap);
        Assert.Null(s.PistonGap);
        c.Intake.A.Offset = 32;
        Assert.Throws<InvalidDataException>(() => c.Validate());
        c.Intake.A.Offset = 0;
        c.Rod = 32;
        Assert.Throws<InvalidDataException>(() => c.Validate());
    }

    [Fact]
    public void ForceCurveHasNoExtrapolation()
    {
        var v = new ValveAssembly { Rate = 12, Loads = [new(18, 440), new(22, 340), new(29, 200)] };
        Assert.Equal(390, v.Load(20));
        Assert.Equal(200, v.Load(29));
        Assert.Null(v.Load(17));
        Assert.Null(v.Load(30));
        v.BindHeight = 20;
        v.SealGap = 9;
        var s = CycleSolver.Evaluate(v, 10);
        Assert.Equal(-1, s.BindGap!.Value, 8);
        Assert.True(s.Interference);
        Assert.Null(s.SpringN);
    }

    [Fact]
    public void PeriodicCamAndCsvProjectRoundTrip()
    {
        string file = Path.GetTempFileName();
        try
        {
            File.WriteAllText(file, "crank_deg,lift_mm\n0,1\n90,8\n180,0\n640,0\n720,1\n");
            var c = new EngineConfiguration();
            c.Exhaust.Cam.Samples = Curves.Read(file, true);
            File.WriteAllText(file, "height_mm,force_n\n30,160\n18,400\n");
            c.Exhaust.B.Loads = Curves.Read(file, false);
            ProjectFiles.Save(file, c);
            var d = ProjectFiles.Read(file);
            Assert.Equal(8, d.Exhaust.Cam.At(90).Lift);
            Assert.Equal(1, d.Exhaust.Cam.At(720).Lift);
            Assert.Equal(d.Exhaust.Cam.At(-5), d.Exhaust.Cam.At(715));
            Assert.Equal(280, d.Exhaust.B.Load(24));
            Assert.Equal(c.Exhaust.Cam.Samples, d.Exhaust.Cam.Samples);
            Assert.Equal(c.Exhaust.B.Loads, d.Exhaust.B.Loads);
            Assert.True(d.Exhaust.B.Replacement);
            Assert.False(d.Demo);
            File.WriteAllText(file, "{\"Version\":100}");
            Assert.Throws<InvalidDataException>(() => ProjectFiles.Read(file));
            File.WriteAllText(file, "crank_deg,lift_mm\n0,1\n90,8\n90,2\n");
            Assert.Throws<InvalidDataException>(() => Curves.Read(file, true));
        }
        finally { File.Delete(file); }
    }

    [Fact]
    public void ExportMatchesScrubAndCamRatio()
    {
        string file = Path.GetTempFileName();
        try
        {
            var c = new EngineConfiguration();
            var cycle = CycleSolver.Solve(c);
            ProjectFiles.Export(file, c, cycle);
            var rows = File.ReadLines(file).Skip(1);
            Assert.Equal(4 * CycleSolver.Count, rows.Count());
            var cells = rows.ElementAt(4 * 800 + 1).Split(',');
            Assert.Equal("40", cells[1]);
            Assert.Equal("B", cells[5]);
            Assert.Equal(cycle.Traces[1].At(80).Lift, double.Parse(cells[11], CultureInfo.InvariantCulture));
            Assert.Empty(cells[16]);
        }
        finally { File.Delete(file); }
    }

    [Fact]
    public void PocketTravelIncludesCrownAndBothEdges()
    {
        var p = new ValvePair { ClosedDeckGap = 2, HeadDiameter = 20, PocketDepth = 4, PocketWidth = 24 };
        Assert.Equal(6, p.TravelLimit(0));
        p.PocketCenter = 3;
        Assert.Equal(2, p.TravelLimit(0));
        p.PocketCenter = -3;
        Assert.Equal(2, p.TravelLimit(0));
        p.PocketCenter = 0;
        p.Inclination = 30;
        p.PocketWidth = 16;
        double cos = Math.Cos(Math.PI / 6);
        double t = 2 / cos;
        // The lower edge clears the left shoulder but the face meets the right lip.
        Assert.Equal(t + (8 - t * .5 + 10 * cos) * .5, (p with { PocketDepth = 20 }).TravelLimit(0)!.Value, 8);
        // A wider pocket lets the upper corner descend past the lip before it hits the wall.
        p.PocketWidth = 34;
        p.PocketDepth = 20;
        Assert.Equal((17 - 10 * cos) / .5, p.TravelLimit(0)!.Value, 8);
        p.HeadDiameter = null;
        Assert.Null(p.TravelLimit(0));
    }

    [Fact]
    public void PistonAndPocketTravel()
    {
        var c = new EngineConfiguration();
        c.Intake.ClosedDeckGap = 1;
        c.Intake.PocketDepth = 2;
        c.Intake.Inclination = 30;
        var result = CycleSolver.Solve(c);
        Assert.Equal(0, result.Piston[0].Drop, 9);
        Assert.Equal(c.Stroke, result.Piston[1800].Drop, 9);
        Assert.Equal(0, result.Piston[3600].Velocity, 9);
        Assert.Equal(3 / Math.Cos(Math.PI / 6), result.Traces[0].At(360).PistonGap!.Value, 8);
    }
}

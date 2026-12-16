using FishGfx.EngineSim.Core;
using Xunit;

namespace FishGfx.EngineSim.Tests;

public class A14NetTests
{
    [Fact]
    public void NominalBlockAndVolumes()
    {
        var c = A14Net.Create();
        var e = Assert.IsType<InlineFour>(c.Engine);
        Assert.Equal(1364, 4 * e.SweptCc(c.Stroke), 1);
        Assert.Equal(9.5, e.VolumeCc(c.Stroke, c.Stroke) / e.VolumeCc(c.Stroke, 0), 8);
        Assert.Equal(130.3, c.Rod);
        Assert.Equal(82.6, CycleSolver.PistonAt(c, 180).Drop, 8);
        Assert.Equal(40.64, CycleSolver.PistonAt(c, 80).Drop, 2);
        Assert.Equal(28, c.Intake.HeadDiameter);
        Assert.Equal(25, c.Exhaust.HeadDiameter);
        Assert.Throws<InvalidDataException>(() => (e with { PistonDiameter = 75 }).Validate());
    }

    [Fact]
    public void FiringAndPistonPairsStaySynchronized()
    {
        var c = A14Net.Create();
        int[] order = [1, 3, 4, 2];
        for (int j = 0; j < 4; j++)
            Assert.Equal(360, InlineFour.LocalCrank(order[j], 360 + 180 * j));
        for (int angle = 0; angle < 720; angle += 13)
        {
            double Position(int number) => CycleSolver.PistonAt(c, InlineFour.LocalCrank(number, angle)).Drop;
            Assert.Equal(Position(1), Position(4), 8);
            Assert.Equal(Position(2), Position(3), 8);
        }
    }

    [Fact]
    public void CheckingHeightIsAppliedToTheGeneratedProfiles()
    {
        var c = A14Net.Create();
        var cycle = CycleSolver.Solve(c);
        Assert.Equal(1.27, c.Threshold);
        Assert.Equal(8.382, cycle.Traces[0].PeakLift, 6);
        Assert.Equal(6.2738, cycle.Traces[2].PeakLift, 6);
        Assert.Equal(180, cycle.Traces[0].Timing.Duration, 4);
        Assert.Equal(165, cycle.Traces[2].Timing.Duration, 4);
        Assert.Null(cycle.Traces[0].MinPiston);
        c.Intake.ClosedDeckGap = 2;
        Assert.Null(c.Intake.TravelLimit(0));
        c.Intake.Inclination = 0;
        Assert.Null(c.Intake.TravelLimit(0));
        c.Intake.PocketDepth = 0;
        Assert.Equal(2, c.Intake.TravelLimit(0));
    }

    [Fact]
    public void EngineRoundTripAndLegacyDefaults()
    {
        string path = Path.GetTempFileName();
        try
        {
            var c = A14Net.Create();
            c.Exhaust.Cam.Advance = -12;
            ProjectFiles.Save(path, c);
            var d = ProjectFiles.Read(path);
            Assert.Equal(c.Engine, d.Engine);
            Assert.Equal(c.Intake, d.Intake);
            Assert.Equal(c.Exhaust, d.Exhaust);
            File.WriteAllText(path, """{"Version":1,"Stroke":82,"Rod":138,"Intake":{"ClosedDeckGap":3}}""");
            var legacy = ProjectFiles.Read(path);
            Assert.Null(legacy.Engine);
            Assert.Equal(82, legacy.Stroke);
            Assert.Equal(138, legacy.Rod);
            Assert.Equal(3, legacy.Intake.TravelLimit(0));
        }
        finally { File.Delete(path); }
    }
}

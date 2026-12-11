using Xunit;

namespace FishGfx.ManifoldCad.Tests;

public sealed class RunnerLengthTests
{
	[Fact]
	public void NumericalLengthMatchesAnalyticArcAndSurvivesSubdivision()
	{
		var span = new CubicSpan(new(0,0,0),new(0,100,0),new(100,100,0),new(100,0,0));
		// Speed is 300 * ((1-t)^2 + t^2), with integral 200.
		Assert.InRange(RunnerLength.ArcLength(span),199.999,200.001);
		var (left,right) = span.Split(0.37);
		Assert.InRange(RunnerLength.ArcLength(left)+RunnerLength.ArcLength(right),199.998,200.002);
		Assert.False(RunnerLength.Measure(null,null,null).Available);
	}
}

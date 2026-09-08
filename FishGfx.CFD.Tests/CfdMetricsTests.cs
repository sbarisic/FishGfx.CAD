using FishGfx.CFD;
using Xunit;

namespace FishGfx.CFD.Tests;

public sealed class CfdMetricsTests
{
	[Theory]
	[InlineData(0, 2, 1)]
	[InlineData(1, 3, 0.75)]
	[InlineData(3, 1, 0.25)]
	[InlineData(2, 0, 0)]
	[InlineData(0, 0, 0)]
	public void TransientBackflowUsesGrossMagnitude(double forward, double reverse, double expected)
	{
		LegacyVtkDataSet MixedPatch(double direction)
		{
			LegacyVtkDataSet patch = Patch(101325, 1, 0.1, default);
			// Two equal-area faces with opposing velocities.
			patch = new() { Points = patch.Points, Cells = [patch.Cells[0], patch.Cells[0]] };
			patch.CellScalars["p"] = [101325, 101325];
			patch.CellScalars["rho"] = [1, 1];
			patch.CellScalars["Ma"] = [0.1, 0.1];
			patch.CellVectors["U"] = [new(0, 0, direction * forward), new(0, 0, -direction * reverse)];
			return patch;
		}
		var (metric, _) = CfdMetrics.CalculateTransientFrame(0, 0, 0,
			[new("in", "inlet", MixedPatch(-1)), new("out", "outlet", MixedPatch(1))],
			CfdFluidPreset.IdealAirExhaustV1, 1e-5);
		Assert.Equal(expected, metric.LocalInletBackflowFraction, 12);
		Assert.Equal(expected, metric.OutletBackflowFraction, 12);
	}

	[Fact]
	public void PressureLossUsesMassFluxWeightedTotalPressure()
	{
		LegacyVtkDataSet inletA = Patch(110000, 1.0, 0.1, new VtkVector(0, 0, -2));
		LegacyVtkDataSet inletB = Patch(108000, 2.0, 0.1, new VtkVector(0, 0, -1));
		LegacyVtkDataSet outlet = Patch(100000, 1.0, 0.1, new VtkVector(0, 0, 4));
		LegacyVtkDataSet walls = Patch(100000, 1.0, 0, default);
		walls.CellScalars["yPlus"] = [20];
		CfdResultSummary result = CfdMetrics.Calculate(
			[
				new("a", "inlet", inletA),
				new("b", "inlet", inletB),
				new("out", "outlet", outlet),
				new("walls", "walls", walls),
			],
			CfdFluidPreset.IdealAirExhaustV1,
			CfdRunStatus.Converged);
		Assert.NotNull(result.PressureLossPa);
		Assert.InRange(result.PressureLossPa!.Value, 8500, 9500);
		Assert.Equal(20, result.YPlusAreaWeightedMean);
		Assert.Equal(1, result.WallAreaBelowTargetFraction);
	}

	private static LegacyVtkDataSet Patch(double p, double rho, double ma, VtkVector velocity)
	{
		LegacyVtkDataSet result = new()
		{
			Points = [new(0, 0, 0), new(1, 0, 0), new(0, 1, 0)],
			Cells = [new VtkCell(5, [0, 1, 2])],
		};
		result.CellScalars["p"] = [p];
		result.CellScalars["rho"] = [rho];
		result.CellScalars["T"] = [p / (CfdFluidPreset.IdealAirExhaustV1.SpecificGasConstant * rho)];
		result.CellScalars["Ma"] = [ma];
		result.CellVectors["U"] = [velocity];
		return result;
	}
}

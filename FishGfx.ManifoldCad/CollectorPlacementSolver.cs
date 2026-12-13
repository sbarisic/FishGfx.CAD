using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal static class CollectorPlacementSolver
{
	internal static CadCollectorSystem Layout(CadCollectorSystem source, CadFrame outlet, int ports,
		double diameter, double wall, double? entryDegrees = null)
	{
		var system = source.DeepClone();
		if (ports < 2 || diameter <= 2 * wall || wall <= 0 || !double.IsFinite(diameter))
			throw new ArgumentException("Choose two or more ports and a valid pipe diameter and wall.");
		if (system.Inlets.Count == 0)
			for (int i = 0; i < ports; i++)
				system.Inlets.Add(new() { Name = $"Inlet {i + 1}", LocalFrame = new(default, new(1,0,0), new(0,1,0)) });
		if (ports != system.Inlets.Count) throw new ArgumentException("Choose one port per inlet.");
		system.OutletFrame = outlet;
		var profile = RunnerSectionProfile.FromCircular(new(diameter, wall));
		CompactCollector.Pack(system, Enumerable.Repeat(profile, ports).ToArray(), fixedOutlet: true, entryDegrees: entryDegrees);
		system.RecalculateBranchPaths();
		return system;
	}
}

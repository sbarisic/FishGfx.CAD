namespace FishGfx.Cad;

public enum CurveTangentMode { Manual, Automatic, Aligned, Mirrored }

public sealed record CurveRule(CurveTangentMode Mode = CurveTangentMode.Manual,
	int LockedAxes = 0, bool TangentLocked = false, double LockedLength = 0);

// Routing preferences are stored independently of the exact geometry hash.
public sealed record RunnerLengthIntent(double Extra = 0, double? ManualHeight = null, bool Locked = false)
{
	internal bool Valid => double.IsFinite(Extra) && Extra >= 0 &&
		(ManualHeight == null || double.IsFinite(ManualHeight.Value) && ManualHeight > 0);
}

public sealed record CurveSettings(double MinimumRadius = 0, double Clearance = 0,
	double TargetLength = 0, double Tolerance = 2, double MaximumMove = 20)
{
	internal bool Valid => new[] { MinimumRadius, Clearance, TargetLength, Tolerance, MaximumMove }
		.All(v => double.IsFinite(v) && v >= 0);
}

namespace FishGfx.Cad;

internal static class RunnerEditPreview
{
	internal static IReadOnlyList<RunnerFeature> Complete(RunnerGraphPlan plan, List<RunnerFeature> features)
	{
		if (features.Count >= plan.Features.Count ||
			plan.Features[features.Count].Kind != RunnerFeatureKind.CubicBezier) return null;

		var frame = features.Count == 0 ? plan.StartFrame : features[^1].ExitFrame;
		var profile = features.Count == 0 ? plan.StartProfile : features[^1].OutputProfile;
		for (int i = features.Count; i < plan.Features.Count; i++)
		{
			var spec = plan.Features[i];
			var start = frame;
			CadPoint3 c1 = default, c2 = default, center = default;
			if (spec.Kind == RunnerFeatureKind.CubicBezier)
			{
				c1 = start.Origin + start.Tangent * spec.StartHandleLengthMillimetres;
				if (spec.ConstrainedEndFrame is { } target)
				{
					frame = target;
					c2 = target.Origin - target.Tangent * spec.EndHandleLengthMillimetres;
				}
				else
				{
					c2 = start.TransformLocalPoint(spec.Control2Local);
					var end = start.TransformLocalPoint(spec.EndLocal);
					// Approximate the profile orientation for subsequent handles. A coincident
					// end and control point must still leave a draggable endpoint.
					var normal = start.Normal;
					var tangent = start.Tangent;
					for (int step = 1; step <= 24; step++)
					{
						double t = step / 24d, s = 1 - t;
						var direction = (c1 - start.Origin) * (s*s) + (c2 - c1) * (2*s*t) + (end - c2) * (t*t);
						if (direction.LengthSquared < 1e-18) continue;
						tangent = direction.Normalized();
						normal = new CadFrame(end, tangent, normal).Normal;
					}
					frame = new CadFrame(end, tangent, normal);
				}
			}
			else if (spec.Kind == RunnerFeatureKind.Bend)
			{
				var radial = CadFrame.RotateAround(start.Normal, start.Tangent, spec.RotationRadians);
				center = start.Origin + radial * spec.RadiusMillimetres;
				var axis = CadPoint3.Cross(-radial, start.Tangent).Normalized();
				CadPoint3 Rotate(CadPoint3 v) => CadFrame.RotateAround(v, axis, spec.SweepRadians);
				frame = new(center + Rotate(start.Origin - center), Rotate(start.Tangent), Rotate(start.Normal));
			}
			else
			{
				frame = spec.ConstrainedEndFrame ?? new CadFrame(
					start.Origin + start.Tangent * spec.LengthMillimetres, start.Tangent,
					CadFrame.RotateAround(start.Normal, start.Tangent, spec.RotationRadians));
			}
			features.Add(new RunnerFeature(spec.NodeId, spec.Kind, start, frame, profile, spec.OutputProfile,
				spec.LengthMillimetres, center, spec.RadiusMillimetres, spec.SweepRadians, spec.RotationRadians, c1, c2));
			profile = spec.OutputProfile;
		}
		return features.AsReadOnly();
	}
}

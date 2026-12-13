using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private FlangeFinish finish;
	private Task<FlangeFinish> finishJob;
	private (long Epoch, long Revision) finishKey;
	private string finishError;
	private long finishStarted;
	private long markFilletUntil;
	private bool Finishing => finishJob is { IsCompleted: false };
	private bool FinishReady => project.FlangeFillets && finish != null && finishKey == (projectEpoch,document.Revision);
	private string FinishLabel => FinishReady
		? $"R{finish.Radius:F1} mm   /   flat {finish.Clearance:F3} mm"
		: finishError != null ? "Failed - check status or rebuild"
		: Finishing ? "Finding shared radius..." : "Rebuild to calculate radius";

	private void SetFillets(bool enabled, bool record)
	{
		if (builder.Active || viewport.Dragging != null)
			throw new InvalidOperationException("Finish the current edit first.");
		if (record)
		{
			curveHistory.Check(project);
			var before = new CurveEditHistory.State([], Guid.Empty, null, null, Fillets: project.FlangeFillets);
			curveHistory.Record(before, before with { Fillets = enabled });
			curveHistory.Mark(project);
		}
		project.FlangeFillets = enabled;
		ClearFinish();
		if (enabled && project.Runners.Count > 0) QueueExactBuilds(CaptureExactProjectSnapshot(), false);
		ui.SetStatus(enabled ? "Automatic outside fillets enabled. STEP will export one solid." :
			"Flange fillets off. STEP will export the original assembly.");
	}

	private void ClearFinish()
	{
		markFilletUntil = 0;
		finish = null;
		finishError = null;
		viewport.SetFinish(null);
	}

	// Run only after base publication, on the serialized native document queue.
	// An edit can supersede an in-flight job. Do not queue intermediate revisions.
	private void PumpFinish(bool wait = false)
	{
		var key = (projectEpoch, document.Revision);
		bool ready = project.FlangeFillets && project.Runners.Count > 0 &&
			project.Runners.All(r => r.ExactBuild.IsCurrent) && project.CollectorSystems.All(c => c.ExactBuild.IsCurrent);
		if ((finish != null || finishError != null) && (!ready || key != finishKey)) ClearFinish();
		if (finishJob != null && (finishJob.IsCompleted || wait))
		{
			try
			{
				var candidate = finishJob.GetAwaiter().GetResult();
				if (ready && key == finishKey)
				{
					viewport.SetFinish(candidate.Mesh);
					finish = candidate;
					project.LastFilletRadius = candidate.Radius;
					ui.SetStatus($"One-piece STEP ready. {FinishLabel} at port {finish.Port} ({finish.LimitingFeature}).");
				}
			}
			catch (Exception error)
			{
				if (ready && key == finishKey) finishError = error.Message;
			}
			finally { finishJob = null; }
			if (finishError != null) ui.SetStatus(finishError, true);
		}
		if (!ready || finish != null || finishError != null || finishJob != null || HasPendingRegeneration()) return;
		finishKey = key;
		finishStarted = Environment.TickCount64;
		try { finishJob = document.FinishFlangeAsync(project); }
		catch (Exception error) { finishError = error.Message; ui.SetStatus(finishError, true); return; }
		if (wait) PumpFinish(true);
	}

	private void EnsureFinishedMetal()
	{
		EnsureExactSnapshotCurrent();
		if (!project.FlangeFillets) return;
		PumpFinish(true);
		if (!FinishReady) throw new InvalidOperationException(finishError ?? "Rebuild the flange fillets first.");
	}
}

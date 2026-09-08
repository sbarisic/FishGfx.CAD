using FishGfx.CFD;
using Xunit;

namespace FishGfx.CFD.Tests;

public sealed class CfdResultCacheTests : IDisposable
{
	private readonly string directory = Path.Combine(Path.GetTempPath(), $"fishgfx-cache-{Guid.NewGuid():N}");
	public CfdResultCacheTests() => Directory.CreateDirectory(directory);
	public void Dispose() => Directory.Delete(directory, true);

	[Theory]
	[InlineData(false)]
	[InlineData(true)]
	public void PreparingChangedInputsNeverRelabelsResultsEvenAfterSaveAndReload(bool transient)
	{
		CfdCaseDocument document = Prepared(transient);
		document = document with { Solver = document.Solver with { TotalMassFlowKgPerSecond = 0.2 } };
		CfdCaseDocument prepared = CfdResultCache.ApplyPreparation(document, Toolchain());
		Assert.NotEqual(document.SolveHash, prepared.SolveHash);
		Assert.Null(prepared.Results.Steady);
		Assert.Null(prepared.Results.Transient);
		Assert.Null(prepared.Results.Compute);
		string path = Path.Combine(directory, "case.fgcfd");
		CfdCaseStore.Save(path, prepared);
		CfdCaseDocument again = CfdResultCache.ApplyPreparation(CfdCaseStore.Load(path), Toolchain());
		Assert.Equal(prepared.SolveHash, again.SolveHash);
		Assert.Null(again.Results.Steady);
		Assert.Null(again.Results.Transient);
	}

	[Fact]
	public void ToolchainChangeInvalidatesResultsAndUnchangedPreparationPreservesThem()
	{
		CfdCaseDocument document = Prepared(false);
		Assert.Same(document.Results, CfdResultCache.ApplyPreparation(document, Toolchain()).Results);
		Assert.Null(CfdResultCache.ApplyPreparation(document,
			Toolchain() with { TemplateVersion = "changed" }).Results.Steady);
	}

	[Fact]
	public void CaptureAndStorageChangesInvalidateOnlyDependentResults()
	{
		CfdCaseDocument document = Prepared(true);
		CfdCaseDocument capture = CfdResultCache.ApplyPreparation(document with
		{
			Capture = document.Capture with { RetainedOutputAngleDegrees = 4 },
		}, Toolchain());
		Assert.Equal(document.SolveHash, capture.SolveHash);
		Assert.Null(capture.Results.Transient);
		Assert.Null(capture.Results.TransientSummary);
		Assert.Same(document.Results.Compute, capture.Results.Compute);
		CfdCaseDocument storage = CfdResultCache.ApplyPreparation(document with
		{
			ResultStorage = document.ResultStorage with { CompressionQuality = 7 },
		}, Toolchain());
		Assert.Equal(document.CaptureHash, storage.CaptureHash);
		Assert.Null(storage.Results.Transient);
		Assert.Same(document.Results.TransientSummary, storage.Results.TransientSummary);
	}

	[Theory]
	[InlineData(CfdRunStatus.FatalError, false)]
	[InlineData(CfdRunStatus.Cancelled, false)]
	[InlineData(CfdRunStatus.TimeStepCollapse, false)]
	[InlineData(CfdRunStatus.Converged, true)]
	[InlineData(CfdRunStatus.MaximumIterations, true)]
	public void OnlyCompletedSteadyRunsAreReadAsCaches(CfdRunStatus status, bool expected)
	{
		CfdCaseDocument document = Prepared(false) with
		{
			Results = new() { Steady = new() { Status = status } },
		};
		bool read = false;
		Assert.Equal(expected, CfdResultCache.TryReadSteady(document, () =>
		{
			read = true;
			return document.Results.Steady;
		}, out _));
		Assert.Equal(expected, read);
	}

	[Fact]
	public void MissingOrMalformedSteadyArtifactsAllowRetry()
	{
		CfdCaseDocument document = Prepared(false);
		Assert.False(CfdResultCache.TryReadSteady(document, () =>
			throw new FileNotFoundException(), out _));
		Assert.False(CfdResultCache.TryReadSteady(document, () =>
			throw new InvalidDataException("VTK is incomplete"), out _));
	}

	[Fact]
	public void RetainedCaptureIdentitySurvivesPrepareButRejectsRecaptureChanges()
	{
		CfdCaseDocument document = Prepared(true);
		Directory.CreateDirectory(Path.Combine(directory, "VTK"));
		Directory.CreateDirectory(Path.Combine(directory, "postProcessing"));
		File.WriteAllText(Path.Combine(directory, "run-status.txt"), "transient-complete");
		Assert.False(CfdResultCache.CanReuseCapture(directory, document));
		CfdResultCache.RecordCapture(directory, document);
		Assert.True(CfdResultCache.CanReuseCapture(directory, document));
		CfdCaseDocument changed = CfdResultCache.ApplyPreparation(document with
		{
			Capture = document.Capture with { RetainedOutputAngleDegrees = 4 },
		}, Toolchain());
		Assert.False(CfdResultCache.CanReuseCapture(directory, changed));
		Assert.False(CfdResultCache.CanReuseCapture(directory,
			CfdResultCache.ApplyPreparation(changed, Toolchain())));
		CfdCaseDocument compressed = CfdResultCache.ApplyPreparation(document with
		{
			ResultStorage = document.ResultStorage with { CompressionQuality = 7 },
		}, Toolchain());
		Assert.True(CfdResultCache.CanReuseCapture(directory, compressed));
		CfdResultCache.InvalidateCapture(directory);
		Assert.False(CfdResultCache.CanReuseCapture(directory, document));
	}

	[Fact]
	public void TransientCacheRequiresEmbeddedHashesAndReadableArtifact()
	{
		CfdCaseDocument document = Prepared(true);
		string path = Path.Combine(directory, "transient.fgflow");
		VerifiedOpenFoamResults frame = new(new() { Points = [new(0, 0, 0)], Cells = [] }, []);
		string hash = FgFlowWriter.Write(path, document.SolveHash!, document.CaptureHash!, 3,
			[new(0, 0, 0, frame)], new());
		document = document with { Results = document.Results with
		{
			Transient = new("transient.fgflow", hash, 3, 1, new()),
		}};
		string casePath = Path.Combine(directory, "case.fgcfd");
		Assert.True(CfdResultCache.TryReadTransient(casePath, document));
		Assert.False(CfdResultCache.TryReadTransient(casePath, document with { SolveHash = "different" }));
		Assert.False(CfdResultCache.TryReadTransient(casePath, document with { CaptureHash = "different" }));
		File.WriteAllText(path, "corrupt");
		Assert.False(CfdResultCache.TryReadTransient(casePath, document));
		File.Delete(path);
		Assert.False(CfdResultCache.TryReadTransient(casePath, document));
	}

	private static CfdCaseDocument Prepared(bool transient)
	{
		CfdCaseDocument document = CfdResultCache.ApplyPreparation(new()
		{
			SourceHash = "source",
			AnalysisMode = transient ? CfdAnalysisMode.EngineTransient : CfdAnalysisMode.Steady,
			EngineTransient = transient ? new() { CylinderAssignments =
				[new(1, "one"), new(2, "two"), new(3, "three"), new(4, "four")] } : null,
		}, Toolchain());
		return document with { Results = new()
		{
			Steady = transient ? null : new() { Status = CfdRunStatus.Converged },
			Transient = transient ? new("transient.fgflow", "hash", 3, 360, new()) : null,
			TransientSummary = transient ? new() : null,
			Compute = new(),
		}};
	}

	private static CfdToolchainFingerprint Toolchain() => new(
		"Foundation", "OpenFOAM-14", "14", "linux64GccDPInt32Opt", "/opt/openfoam14/etc/bashrc",
		new string('d', 64), OpenFoamCaseGenerator.TransientTemplateVersion, 3, 1, 2);
}

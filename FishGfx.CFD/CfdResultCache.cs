using System.Text.Json;

namespace FishGfx.CFD;

internal static class CfdResultCache
{
	private const string CaptureIdentityFile = "capture-identity.json";

	internal static CfdCaseDocument ApplyPreparation(
		CfdCaseDocument document, CfdToolchainFingerprint toolchain)
	{
		string mesh = CfdCaseStore.ComputeMeshHash(document, toolchain);
		string solve = CfdCaseStore.ComputeSolveHash(document, toolchain, mesh);
		string? capture = document.AnalysisMode == CfdAnalysisMode.EngineTransient
			? CfdCaseStore.ComputeCaptureHash(document, solve) : null;
		string? result = capture == null ? null : CfdCaseStore.ComputeResultHash(document, capture);
		CfdCaseResults results = document.Results;
		if (!Matches(document.MeshHash, mesh) || !Matches(document.SolveHash, solve))
			results = new();
		else if (document.AnalysisMode == CfdAnalysisMode.EngineTransient)
		{
			if (!Matches(document.CaptureHash, capture))
				results = results with { Transient = null, TransientSummary = null };
			else if (!Matches(document.ResultHash, result))
				results = results with { Transient = null };
		}
		return document with
		{
			Toolchain = toolchain, MeshHash = mesh, SolveHash = solve,
			CaptureHash = capture, ResultHash = result, Results = results,
		};
	}

	internal static bool TryReadSteady(
		CfdCaseDocument document, Func<CfdResultSummary> read, out CfdResultSummary? summary)
	{
		summary = null;
		if (document.Results.Steady?.Status is not
			(CfdRunStatus.Converged or CfdRunStatus.MaximumIterations)) return false;
		try { summary = read(); return true; }
		catch (Exception exception) when (IsInvalidArtifact(exception)) { return false; }
	}

	internal static bool TryReadTransient(string casePath, CfdCaseDocument document)
	{
		if (document.Results.Transient is not CfdTransientResultReference reference) return false;
		try
		{
			string path = Path.GetFullPath(Path.Combine(
				Path.GetDirectoryName(Path.GetFullPath(casePath))!, reference.RelativePath));
			using FgFlowResultSequence sequence = new(path, reference.Sha256);
			return sequence.FrameCount == reference.FrameCount
				&& sequence.Header.AcceptedCycle == reference.AcceptedCycle
				&& Matches(sequence.Header.SolveHash, document.SolveHash)
				&& Matches(sequence.Header.CaptureHash, document.CaptureHash);
		}
		catch (Exception exception) when (IsInvalidArtifact(exception)) { return false; }
	}

	internal static bool CanReuseCapture(string directory, CfdCaseDocument document)
	{
		try
		{
			CaptureIdentity? identity = JsonSerializer.Deserialize<CaptureIdentity>(
				File.ReadAllText(Path.Combine(directory, CaptureIdentityFile)), CfdJson.Options);
			return identity != null && Matches(identity.SolveHash, document.SolveHash)
				&& Matches(identity.CaptureHash, document.CaptureHash)
				&& File.ReadAllText(Path.Combine(directory, "run-status.txt")).Trim() == "transient-complete"
				&& Directory.Exists(Path.Combine(directory, "VTK"))
				&& Directory.Exists(Path.Combine(directory, "postProcessing"));
		}
		catch (Exception exception) when (IsInvalidArtifact(exception)) { return false; }
	}

	internal static void InvalidateCapture(string directory) =>
		File.Delete(Path.Combine(directory, CaptureIdentityFile));

	internal static void RecordCapture(string directory, CfdCaseDocument document)
	{
		ArgumentException.ThrowIfNullOrWhiteSpace(document.SolveHash);
		ArgumentException.ThrowIfNullOrWhiteSpace(document.CaptureHash);
		string path = Path.Combine(directory, CaptureIdentityFile);
		string temporary = path + $".{Guid.NewGuid():N}.tmp";
		try
		{
			File.WriteAllText(temporary, JsonSerializer.Serialize(
				new CaptureIdentity(document.SolveHash, document.CaptureHash), CfdJson.Options));
			File.Move(temporary, path, true);
		}
		finally { File.Delete(temporary); }
	}

	private static bool Matches(string? first, string? second) =>
		!string.IsNullOrWhiteSpace(first) && !string.IsNullOrWhiteSpace(second)
		&& string.Equals(first, second, StringComparison.OrdinalIgnoreCase);

	private static bool IsInvalidArtifact(Exception exception) => exception is
		IOException or InvalidDataException or UnauthorizedAccessException or JsonException or FormatException
		or OverflowException or NotSupportedException or ArgumentException;

	private sealed record CaptureIdentity(string SolveHash, string CaptureHash);
}

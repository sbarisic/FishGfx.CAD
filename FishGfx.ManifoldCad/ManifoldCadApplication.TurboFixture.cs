using System.Diagnostics;
using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private readonly bool autoTurbo;
	private readonly string turboArchive;

	private void CheckTurboFixture()
	{
		var folder=Path.GetFullPath("artifacts/turbo/"+(turboArchive==null?"corsa":"archive"));
		Directory.CreateDirectory(folder);
		if(turboArchive!=null)
		{
			OpenProject(turboArchive);
			if(ui.Error) throw new InvalidOperationException(ui.Status);
			if(loadingScan!=null) WaitForScanFixture();
		}
		SwitchTool(BuildTool.Select);
		EnsureFinishedMetal();
		var version=document.Revision;
		OpenTurbo();
		var original=CurrentTurbo()??throw new InvalidOperationException("Expected a G25 collector.");
		var initial=original.Settings;
		void Require(bool ok,string detail)
		{
			if(!ok) throw new InvalidOperationException("Turbo fixture failed: "+detail+" "+ui.Status);
		}
		ui.EnterTurboFixture(1,"(35+15)/2");
		Require(CurrentTurbo().Settings.CompressorDegrees==25,"numeric entry");
		HistoryStep(false);
		SetTurboNumber(1,33,true);
		SetTurboNumber(1,46,true);
		CancelTurboDrag();
		Require(CurrentTurbo().Settings==initial,"cancel");
		SetTurboNumber(1,50,true);
		SetTurboNumber(1,60,true);
		CommitTurboDrag();
		HistoryStep(false);
		Require(CurrentTurbo().Settings==initial,"undo");
		HistoryStep(true);
		Require(CurrentTurbo().Settings.CompressorDegrees==60,"redo");
		foreach(double angle in new double[]{0,40,65,180,359})
		{
			SetTurboNumber(0,angle,false);
			SetTurboNumber(1,angle/2,false);
			var pose=CurrentTurbo();
			Require(pose.Outlet.Origin==pose.Inlet.Origin,"mount");
			Require((TurboPlacement.Point(pose.Compressor,TurboPlacement.Shaft)-
				TurboPlacement.Point(pose.Inlet,TurboPlacement.Shaft)).Length<1e-6,"shaft");
		}
		SetTurboNumber(0,40,false);
		SetTurboNumber(1,25,false);
		TurboAction("Bearing");
		Require(document.Revision==version,"angle edit rebuilt metal");
		var saved=CurrentTurbo().Settings;
		string copy=Path.Combine(folder,"roundtrip.fgcad");
		if(string.Equals(Path.GetFullPath(copy),turboArchive,StringComparison.OrdinalIgnoreCase))
			throw new InvalidOperationException("Use a source outside the test output path.");
		SaveArchive(copy);
		OpenProject(copy);
		Require(!ui.Error && project.View.Turbos[original.Id]==saved,"round trip");
		if(loadingScan!=null) WaitForScanFixture();
		EnsureFinishedMetal();
		OpenTurbo(original.Id);
		string fit=Path.Combine(folder,"fit.step");
		ExportMetal(fit,true);
		Require(!ui.Error && File.Exists(fit) && File.ReadAllText(fit).Contains("PSR4849G"),"fit export");
		using(var verify=CadDocument.CreateAsync().GetAwaiter().GetResult())
		{
			var part=new CadPart();
			verify.ImportStepAsync(part,fit).GetAwaiter().GetResult();
		}
		string metal=Path.Combine(folder,"metal.step"),gas=Path.Combine(folder,"gas.step");
		ExportStep(metal);
		Require(!ui.Error && !File.ReadAllText(metal).Contains("PSR4849G"),"production export");
		ExportGasStep(gas);
		Require(!ui.Error && !File.ReadAllText(gas).Contains("PSR4849G"),"gas export");
		TurboAction("Bearing");
		SetTurboNumber(1,0,false);
		var t=CurrentTurbo();
		viewport.FrameCurve(CadPoint3.Lerp(TurboPlacement.Point(t.Inlet,TurboPlacement.Shaft),project.Mates.First().LocalFrame.Value.Origin,.48),200);
		ui.SetStatus("Drag the gold ring to rotate the turbo or the blue ring to clock the compressor.");
		viewport.SetOrbit(35,-18,true);
		if(currentScan is { State.Visible:true } scan)
		{
			var samples=scan.TurboSamples().GetAwaiter().GetResult();
			var timings=new double[15];
			var timer=Stopwatch.StartNew();
			var h=TurboScanAnalysis.Measure(t,samples,scan.Model,default);
			double cold=timer.Elapsed.TotalMilliseconds;
			for(int j=0;j<timings.Length;j++)
			{
				timer.Restart();
				TurboScanAnalysis.Measure(t,samples,scan.Model,default);
				timings[j]=timer.Elapsed.TotalMilliseconds;
			}
			Array.Sort(timings);
			Console.WriteLine($"TURBO_SCAN samples={samples.Length} hits={string.Join(",",h.Counts)} cold={cold:F2} median_ms={timings[7]:F2}");
		}
		Console.WriteLine($"TURBO_OK fit={fit}");
	}
}

internal sealed partial class CadUi
{
	internal void EnterTurboFixture(int index,string value)
	{
		ui.FocusControl(angles[index]);
		UpdateTurboFocus(false);
		angles[index].Text=value;
		UpdateTurboFocus(true);
	}
}

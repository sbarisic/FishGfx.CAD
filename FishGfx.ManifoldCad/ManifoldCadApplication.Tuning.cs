using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private void SetTune(AutoRouteSession r,double? length,double? manual,bool absolute=false,bool delay=false)
	{
		int i=r.Selected;
		var prior=r.Intent(i);
		if (prior.Locked || r.Sources[i].Protected)
			throw new InvalidOperationException($"Unlock runner {i+1} and its sections before changing length.");
		double? baseline=r.Baseline?.Answer.Pipes[i].Length;
		if (absolute && baseline.HasValue && length<baseline-0.0005)
			throw new FormatException($"Final length must be at least {baseline:F2} mm.");
		r.RequestedFinal=absolute && baseline==null ? length : null;
		double extra=absolute ? Math.Max(0,(length??0)-(baseline??length??0)) : length??prior.Extra;
		r.Intents[i]=new(extra,manual);
		r.EditIndex=i;
		if (delay)
		{
			r.Invalidate();
			r.PendingAt=Environment.TickCount64+150;
			r.Progress="Updating preview...";
		}
		else StartRouting(true);
	}

	private void LengthInspector(AutoRouteSession r)
	{
		int i=r.Selected;
		var intent=r.Intent(i);
		var pipe=r.Answer?.Pipes[i];
		var tune=r.Answer?.Tuning?[i];
		bool manual=intent.ManualHeight.HasValue;
		var basis=r.Baseline?.Answer.Pipes[i];
		double shortest=basis?.Length ?? 0;
		double goal=shortest+(intent.Locked?0:intent.Extra);
		bool busy=r.Search!=null || r.PendingAt>0;
		var actions=new List<string> { "Add length","Final length",manual?"Auto height":"Manual height","Reset length",
			intent.Locked?"Unlock runner":"Lock runner","Show gap","Prev runner","Next runner",
			busy?"Stop search":r.Answer==null?"Recalculate":r.Answer.Matched?"Apply changes":"Use closest","Discard" };
		var notes=new List<string>();
		string before=i<r.Before.Count ? r.Before[i] : "--";
		bool preserved=intent.Extra==0 && !manual && pipe!=null && Math.Abs(pipe.Length-goal)>r.Settings.Tolerance;
		notes.Add(preserved ? $"Before {before} mm    Original path" :
			$"Before {before}    Target {(basis==null?"...":goal.ToString("F2"))} mm");
		if (pipe!=null)
		{
			double error=tune?.Error??(pipe.Length-goal);
			notes.Add((preserved ? "Preserved" : $"Error {error:+0.00;-0.00;0.00}")+$"   R {pipe.Radius:F1}   Gap ~{r.Answer.Clearance.Gap:F2}");
			int others=r.Answer.Pipes.Where((p,k)=>i!=k && r.Sources[k].Previous is {} old && !SameRoute(old,p.Spans)).Count();
			notes.Add(!r.Answer.Matched ? "Outside tolerance. Review changes." :
				$"{(tune?.Height<0?"Opposite side":tune?.Height>0?"Upward":"No new arch")}   /   {others} other pipes changed");
		}
		else notes.Add(r.Progress is { Length:>38 } status ? status[..35]+"..." : r.Progress??"Recalculate to preview");
		if (r.Warning!=null) notes.Add(r.Warning);
		else if (r.Answer?.Diagnostic is {} reason) notes.Add(reason);
		else notes.Add($"Tolerance +/-{r.Settings.Tolerance:F2} mm");
		bool locked=intent.Locked || r.Sources[i].Protected;
		ui.CurveInspector($"RUNNER {i+1}   /   INLET {r.Slot(i)+1}   /   LENGTH",
			["Shortest mm",r.Absolute?"Final mm":"Extra mm",manual?"Arch mm":"Auto rise mm","Preview mm","Tolerance mm"],
			[shortest,r.Absolute ? r.RequestedFinal??goal : intent.Extra,
				intent.ManualHeight??Math.Abs(tune?.Height??0),pipe?.Length??0,r.Settings.Tolerance],
			-1,actions.ToArray(),notes.ToArray(),locked?31:manual?25:29);
		ui.RoutePage(4,r.Absolute,manual,locked);
	}

	private static bool SameRoute(CubicSpan[] a,CubicSpan[] b) =>
		a.Length==b.Length && a.Zip(b).All(pair=>
			(pair.First.A-pair.Second.A).Length<0.001 && (pair.First.B-pair.Second.B).Length<0.001 &&
			(pair.First.C-pair.Second.C).Length<0.001 && (pair.First.D-pair.Second.D).Length<0.001);
}

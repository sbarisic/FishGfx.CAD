using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication
{
	private void RouteInspector(AutoRouteSession route)
	{
		var d = route.Drafts[route.Selected];
		var c = route.Layout;
		var a = c.OutletFrame.Origin;
		var b = c.OutletFrame.ToEulerDegrees();
		var s = route.Settings;
		bool shortest = route.Mode == RoutingMode.Shortest;
		ui.ShowRouteModes(route.Page == 2 ? route.Mode : null);
		if (route.Page==4) { LengthInspector(route); return; }
		ui.RoutePage(route.Page,false,false,false);
		ui.PipeScope(route.Page==1 && route.Existing,route.AllPipes);
		string[] labels = route.Page switch
		{
			0 => ["X mm","Y mm","Z mm","RX deg","RY deg","RZ deg"],
			1 => ["Pipe OD mm","Wall mm",route.Existing?"Loft (fixed)":"Loft mm"],
			3 => ["Height mm","Entry angle","Pipe spacing","Wall mm","Auto height","Total height"],
			2 when shortest => ["Min R (0 auto)","Clearance","Tolerance"],
			_ => ["Goal (0 auto)","Tolerance","Min R (0 auto)","Clearance"]
		};
		double[] values = route.Page switch
		{
			0 => [a.X,a.Y,a.Z,b.X,b.Y,b.Z],
			1 => [d.Diameter,d.Wall,d.Loft],
			3 => [c.AutoLength ? 0 : c.MergeLength,CompactCollector.EntryDegrees(c),c.InletClearance,
				c.OutletProfile.WallThicknessMillimetres,c.OutletProfile.OuterDiameterMillimetres,CompactCollector.Reach(c)],
			2 when shortest => [s.MinimumRadius,s.Clearance,s.Tolerance],
			_ => [s.TargetLength,s.Tolerance,s.MinimumRadius,s.Clearance]
		};
		var answer = route.Answer;
		var actions = new List<string>
		{
			route.Search != null ? "Stop search" : "Recalculate", "Discard",
			c.HasG25 ? "Outlet: G25" : "Outlet: Plain", route.Assign ? "Swap: on" : "Swap: off",
			route.Pins.TryGetValue(route.Selected,out int slot) ? $"Unpin inlet {slot+1}" : "Pin inlet", "Next inlet"
		};
		var notes = new List<string>();
		if (answer != null)
		{
			actions.Add(answer.Matched ? "Apply routes" : shortest ? "Review lengths" : "Accept unequal");
			actions.Add("Show gap");
			notes.Add(answer.Target is double target
				? $"Goal {target:F2}   Spread {answer.Spread:F2} mm"
				: $"Total {answer.Total:F1} mm");
			notes.Add($"R {answer.Pipes.Min(p=>p.Radius):F1}   Gap ~{answer.Clearance.Gap:F2} mm");
		}
		else
		{
			actions.Add("Frame outlet");
			actions.Add("Rotate / Move");
			notes.Add(route.Progress ?? "Provisional curves only");
		}
		if (route.Page == 3)
		{
			actions.Add("Compact collector");
			actions.Add("Standard collector");
			notes.Add("0 mm = auto   /   0-35 deg from axis");
		}
		else
		{
			actions.Add("Prev runner");
			actions.Add("Next runner");
		}
		string hint = shortest ? route.Page == 2 ? "Use Length to raise a pipe" : "Independent runner lengths"
			: s.TargetLength == 0 ? "Auto equal length" : "Manual length target";
		if (route.Page==1) notes.Add(route.Existing && !route.AllPipes
			? $"Resize runner {route.Selected+1} only" : "Resize all runners");
		notes.Add(route.Warning ?? hint);
		string mode = shortest ? "Shortest" : "Equal length";
		ui.CurveInspector($"AUTO ROUTE / {mode} / Runner {route.Selected+1}",labels,values,-1,actions.ToArray(),notes.ToArray(),
			route.Page == 3 ? 48 : route.Existing && route.Page == 1 ? 4 : 0);
	}

	private void RouteNumber(int index,double value)
	{
		var r = builder.Routing;
		if (r.Layout == null) return;
		var c = r.Layout.DeepClone();
		if (r.Page == 4)
		{
			if (index is not (1 or 2)) return;
			if (value<0 || !double.IsFinite(value)) throw new FormatException("Enter a nonnegative dimension.");
			SetTune(r,index==1 ? value : null,index==2 && value>0 ? value : null,index==1 && r.Absolute);
			return;
		}
		if (r.Page == 0)
		{
			var f = c.OutletFrame;
			CadPoint3 Set(CadPoint3 p) => (index % 3) switch
			{
				0 => p with { X=value }, 1 => p with { Y=value }, _ => p with { Z=value }
			};
			if (index < 3) c.OutletFrame = new(Set(f.Origin),f.Tangent,f.Normal);
			else
			{
				var rot = CadQuaternion.FromEulerDegrees(Set(f.ToEulerDegrees()));
				c.OutletFrame = new(f.Origin,rot.Rotate(new(1,0,0)),rot.Rotate(new(0,1,0)));
			}
			r.Layout.OutletFrame = c.OutletFrame;
			viewport.SetSelectedFrame(c.Id,null,c.OutletFrame);
		}
		else if (r.Page == 3)
		{
			if (index is < 0 or > 3) return;
			if (index >= 2 && value <= 0) throw new FormatException("Gap and wall thickness must be positive.");
			if (index == 0) { c.AutoLength = value == 0; c.MergeLength = value; }
			if (index == 2) c.InletClearance = value;
			if (index == 3) c.OutletProfile = c.OutletProfile with { WallThicknessMillimetres = value };
			r.Layout = r.Repack(c,r.Drafts[0].Diameter,r.Drafts[0].Wall,index == 1 ? value : null);
		}
		else if (r.Page == 1) r.ResizePipe(index,value);
		else
		{
			if (value < 0) throw new FormatException("Enter a nonnegative dimension.");
			if (r.Mode == RoutingMode.Shortest) index = index==2 ? 1 : index+2;
			r.Settings = index switch
			{
				0 => r.Settings with { TargetLength = value },
				1 => r.Settings with { Tolerance = value },
				2 => r.Settings with { MinimumRadius = Math.Max(value,project.CurveSettings.MinimumRadius) },
				_ => r.Settings with { Clearance = Math.Max(value,project.CurveSettings.Clearance) }
			};
		}
		StartRouting();
	}

	private void RouteAction(string action)
	{
		var r = builder.Routing;
		if (action == "Discard") { SwitchTool(BuildTool.Select); return; }
		if (r.Layout == null) { if (action == "Place collector") PlaceRoute(); return; }
		int count = r.Drafts.Count;
		switch (action)
		{
			case "Match longest": case "Reset extras":
				if (r.Baseline==null) throw new InvalidOperationException("Wait for a complete shortest route first.");
				r.RequestedFinal=null;
				double longest=Math.Max(r.Baseline.Answer.Pipes.Max(p=>p.Length),r.Answer?.Pipes.Max(p=>p.Length)??0);
				for (int i=0;i<count;i++)
					if (!r.Intent(i).Locked && !r.Sources[i].Protected)
						r.Intents[i]=new(action=="Match longest"?longest-r.Baseline.Answer.Pipes[i].Length:0);
				r.Page=4;
				r.EditIndex=-1;
				r.TuningOnly=false;
				StartRouting(true);
				return;
			case "Length": case "Review lengths":
				if (action=="Review lengths" && r.Answer is { Matched:false, Tuning:{} missed })
					r.Selected=Array.FindIndex(missed,x=>Math.Abs(x.Error)>r.Settings.Tolerance);
				r.Page=4;
				if (r.Mode==RoutingMode.EqualLength) { r.Mode=RoutingMode.Shortest; StartRouting(); }
				return;
			case "Add length": case "Final length": r.Absolute=action=="Final length"; return;
			case "Reset length": SetTune(r,0,null); return;
			case "Auto height": SetTune(r,r.Intent(r.Selected).Extra,null); return;
			case "Manual height": SetTune(r,null,Math.Abs(r.Answer?.Tuning?[r.Selected].Height ?? 0) is >0 and var height ? height : 50); return;
			case "Use closest":
				if (r.Answer?.Tuning is not {} tune) return;
				for (int i=0;i<count;i++)
					if (Math.Abs(tune[i].Error)>r.Settings.Tolerance)
						r.Intents[i]=new(Math.Max(0,r.Answer.Pipes[i].Length-tune[i].Baseline));
				StartRouting(true); return;
			case "Lock runner": case "Unlock runner":
				if (!r.Existing) throw new InvalidOperationException("Apply the initial routes before locking a runner.");
				r.Intents[r.Selected]=r.Intent(r.Selected) with { Locked=action=="Lock runner" };
				StartRouting(); return;
			case "-10": case "-5": case "+5": case "+10": case "+25": case "+50":
				SetTune(r,Math.Max(0,r.Intent(r.Selected).Extra+int.Parse(action)),null,delay:true); return;
			case "Turbo": OpenTurbo(); return;
			case "Pose": case "Position": r.Page = 0; return;
			case "Pipe": r.Page = 1; return;
			case "Apply to all: off": case "Apply to all: on":
				r.AllPipes=!r.AllPipes;
				return;
			case "Mode": case "Targets": r.Page = 2; return;
			case "Shortest": case "Equal length":
				var mode = action == "Shortest" ? RoutingMode.Shortest : RoutingMode.EqualLength;
				if (mode == r.Mode) return;
				r.Mode = mode;
				break;
			case "Merge": r.Page = 3; return;
			case "Compact collector": case "Standard collector": case "Short + angled": case "Auto + parallel":
				var preset = r.Layout.DeepClone();
				preset.AutoLength = action is "Auto + parallel" or "Standard collector";
				if (!preset.AutoLength) preset.MergeLength = CompactCollector.ShortLength(preset);
				r.Layout = r.Repack(preset,r.Drafts[0].Diameter,r.Drafts[0].Wall,preset.AutoLength ? 0 : 20);
				break;
			case "Prev runner": r.Selected = (r.Selected+count-1)%count; return;
			case "Next runner": r.Selected = (r.Selected+1)%count; return;
			case "Stop search": r.Invalidate(); r.Progress=null; ui.SetStatus("Search stopped."); return;
			case "Rotate / Move": ui.Execute("Gizmo"); return;
			case "Frame outlet": viewport.FrameCurve(r.Layout.OutletFrame.Origin,110); return;
			case "Show gap":
				if (r.Answer != null)
				{
					r.ShowGap = true;
					viewport.FrameCurve(r.Answer.Clearance.A,65);
					ui.SetStatus($"Closest to {r.Answer.Clearance.Object}, estimated gap {r.Answer.Clearance.Gap:F2} mm.");
				}
				return;
			case "Apply changes": case "Apply routes": case "Accept unequal": ApplyRoutes(); return;
			case "Swap: on": case "Swap: off":
				r.Assign = !r.Assign;
				if (!r.Assign) r.Pins.Clear();
				break;
			case "Outlet: G25": case "Outlet: Plain":
				var system = r.Layout.DeepClone();
				system.OutletKind = system.HasG25 ? CollectorOutletKind.Plain : CollectorOutletKind.GarrettG25;
				r.Layout = r.Repack(system,r.Drafts[0].Diameter,r.Drafts[0].Wall);
				break;
			case "Pin inlet": case "Next inlet":
				if (r.Intent(r.Selected).Locked) throw new InvalidOperationException("Unlock the runner before changing inlets.");
				r.Assign = true;
				int slot = r.Slot(r.Selected);
				if (action == "Next inlet")
					for (int n = 0; n < count; n++)
					{
						slot = (slot+1)%count;
						if (!r.Pins.ContainsValue(slot) && !Enumerable.Range(0,count).Any(i=>r.Intent(i).Locked && r.OriginalSlot(i)==slot)) break;
					}
				if (r.Pins.Any(kv => kv.Key != r.Selected && kv.Value == slot) ||
					Enumerable.Range(0,count).Any(i=>r.Intent(i).Locked && r.OriginalSlot(i)==slot))
					throw new InvalidOperationException("That inlet is pinned. Unpin it first.");
				r.Pins[r.Selected] = slot;
				break;
			case "Recalculate": break;
			default:
				if (!action.StartsWith("Unpin inlet")) return;
				r.Pins.Remove(r.Selected);
				break;
		}
		StartRouting();
	}

	private void ApplyRoutes()
	{
		var r = builder.Routing;
		if (r.Answer is { Matched:false, Tuning:not null }) throw new InvalidOperationException("Review the closest valid lengths first.");
		if (r.Transaction == null || r.Identity != CurveEditHistory.Identity(project) || r.Reference != currentScan?.State)
			throw new InvalidOperationException("Recalculate before applying.");
		var tx = r.Transaction with { Active=r.Sources[r.Selected].Id, Turbo=r.Turbo??project.View.Turbos.GetValueOrDefault(r.Layout.Id) };
		var prior = RoutingTransaction.Capture(project,tx.Owner,tx.Added);
		curveHistory.Check(project);
		PublishRoutes(tx);
		curveHistory.Record(CurveEditHistory.ForRoutes(prior),CurveEditHistory.ForRoutes(tx));
		curveHistory.Mark(project);
		ui.SetStatus("Applied routes. Ctrl+Z undoes the entire group.");
	}

	private void PublishRoutes(RoutingTransaction tx)
	{
		WaitForRegeneration();
		var staged = tx.Stage(project);
		if (tx.Collector == null)
		{
			foreach (var mate in tx.Added) document.UnbindMateSelectorAsync(mate.Id).GetAwaiter().GetResult();
			document.RemoveCollectorSystemAsync(tx.Owner).GetAwaiter().GetResult();
			viewport.RemoveRunner(tx.Owner);
			foreach (var removed in project.Runners.Where(r => staged.Runners.All(s => s.Id != r.Id)))
			{
				document.RemoveRunnerAsync(removed.Id).GetAwaiter().GetResult();
				viewport.RemoveRunner(removed.Id);
				evaluations.Remove(removed.Id);
				runnerBuildErrors.Remove(removed.Id);
				curveHistory.Valid.Remove(removed.Id);
			}
		}
		else
		{
			var bound = new List<Guid>();
			try
			{
				foreach (var mate in tx.Added)
				{
					document.BindMateSelectorAsync(mate).GetAwaiter().GetResult();
					bound.Add(mate.Id);
				}
			}
			catch
			{
				foreach (var id in bound) document.UnbindMateSelectorAsync(id).GetAwaiter().GetResult();
				throw;
			}
		}
		project.PublishRoute(staged);
		if(tx.Collector!=null && tx.Turbo!=null) project.View.Turbos[tx.Owner]=tx.Turbo;
		else project.View.Turbos.Remove(tx.Owner);
		foreach (var member in tx.Members)
		{
			evaluations.Remove(member.Id);
			curveHistory.Valid.Remove(member.Id);
		}
		selectedMate = project.Mates.FirstOrDefault(m => m.Id == ActiveRunner?.StartMateId);
		selectedPart = project.Parts.FirstOrDefault(p => p.Id == selectedMate?.PartId);
		evaluation = ActiveRunner == null ? null : evaluations.GetValueOrDefault(ActiveRunner.Id);
		nodeCanvas.ClearSelection();
		viewport.SetActiveRunner(ActiveRunner?.Id);
		SwitchTool(tx.Collector == null ? BuildTool.Select : BuildTool.Move);
		if (tx.Collector != null) RegenerateCollectorSystem(project.CollectorSystems.Single(c => c.Id == tx.Owner));
		RefreshUi();
	}
}

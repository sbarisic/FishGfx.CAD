using System.Numerics;
using FishGfx.Cad;
using FishUI.Controls;

namespace FishGfx.ManifoldCad;

internal sealed partial class CadUi
{
	private readonly DropDown outletSelector = new()
	{
		Position = new Vector2(16, 334), Size = new Vector2(276, 28), Visible = false
	};
	internal event Action<CollectorOutletKind> CollectorOutletChanged;

	private readonly Button collectorTurbo = new() { Text="Turbo", Position=new Vector2(214,537), Size=new(78,30), Visible=false };
	private readonly Button autoRouteButton = new() { Text = "Auto Route Runners", Position = new Vector2(16, 537), Size = new(192,30), Visible = false };
	internal event Action AutoRouteRequested;

	private void CreateOutletSelector()
	{
		outletSelector.AddItem(new DropDownItem("G25-550 V-band", CollectorOutletKind.GarrettG25));
		outletSelector.AddItem(new DropDownItem("Plain - combined area", CollectorOutletKind.Plain));
		outletSelector.OnItemSelected += (_, item) =>
		{
			if (!synchronizing) CollectorOutletChanged?.Invoke((CollectorOutletKind)item.UserData);
		};
		inspectorPanel.AddChild(outletSelector);
		autoRouteButton.OnButtonPressed += (_,mouse,_) =>
		{
			if (mouse == global::FishUI.FishMouseButton.Left) AutoRouteRequested?.Invoke();
		};
		inspectorPanel.AddChild(autoRouteButton);
		collectorTurbo.OnButtonPressed+=(_,mouse,_)=>{ if(mouse==global::FishUI.FishMouseButton.Left) TurboCommand?.Invoke("Open"); };
		inspectorPanel.AddChild(collectorTurbo);
	}

	internal void SetCollector(
		CadCollectorSystem system,
		CadCollectorInlet inlet,
		CadPoint3 position,
		CadPoint3 eulerDegrees
	)
	{
		synchronizing = true;
		collectorEditing = true;
		Placement(true);
		inspectorTitle.Text = inlet == null
			? $"COLLECTOR: {system.Name}"
			: $"INLET: {inlet.Name}";
		translation[0].Value = (float)position.X;
		translation[1].Value = (float)position.Y;
		translation[2].Value = (float)position.Z;
		rotation[0].Value = (float)eulerDegrees.X;
		rotation[1].Value = (float)eulerDegrees.Y;
		rotation[2].Value = (float)eulerDegrees.Z;
		if (system.CompactRadial)
		{
			autoRouteButton.Visible = true;
			collectorTurbo.Visible=system.HasG25;
			outletSelector.Visible = true;
			outletSelector.SelectIndex(system.HasG25 ? 0 : 1);
			inspectorPanel.Size = new(CadLayout.RightWidth, 748);
			for (int i = 0; i < parameters.Length; ++i)
			{
				parameterLabels[i].Position = new Vector2(16,368+i*55 + (i >= 3 ? 40 : 0));
				parameters[i].Position = new Vector2(16,393+i*55 + (i >= 3 ? 40 : 0));
			}
		}
		PlaceFillets(system.CompactRadial ? 728 : 528);
		double id = system.OutletBore;
		(string Label, double Value)[] fields = system.CompactRadial
			? new[]
			{
				($"Merge height mm (0 = Auto {system.OutletProfile.OuterDiameterMillimetres:0.#})", system.AutoLength ? 0 : system.MergeLength),
				("Inlet clearance mm", system.InletClearance),
				(system.HasG25 ? "Merge wall mm" : "Outlet wall mm", system.OutletProfile.WallThicknessMillimetres),
				("Inlet angle from axis (0-35 deg)", CompactCollector.EntryDegrees(system)),
				(system.HasG25 ? $"Outlet ID mm (flange OD {G25Flange.Diameter})" : $"Outlet ID mm (OD {system.OutletProfile.OuterDiameterMillimetres:0.#})", id),
				(system.HasG25 ? $"Area mm2  {system.InletArea:0} > {system.OutletArea:0}   Change %" : "Total inlet area mm2",
					system.HasG25 ? 100*(system.OutletArea/system.InletArea-1) : system.InletArea),
			}
			: inlet == null
			? new[]
			{
				("End handle target mm", system.BranchEndHandleLength),
				("Outlet transition setback mm", system.OutletTransitionSetback),
				("Derived outlet OD mm", system.OutletProfile.OuterDiameterMillimetres),
			}
			: new[]
			{
				("Merge station", inlet.MergeStation),
				("Branch handle target mm", inlet.BranchStartHandleLength),
				("Clocking length mm", inlet.ClockingTransitionLength),
			};
		for (int index = 0; index < parameters.Length; ++index)
		{
			bool visible = index < fields.Length;
			parameterLabels[index].Visible = visible;
			parameters[index].Visible = visible;
			parameters[index].Disabled = visible && (system.CompactRadial ? index >= 4 : inlet == null && index == 2);
			if (visible)
			{
				parameterLabels[index].Text = fields[index].Label;
				parameters[index].Value = (float)fields[index].Value;
			}
		}
		synchronizing = false;
	}

	private void OpenCollectorRunnerChecklist()
	{
		if (currentProject == null)
		{
			return;
		}
		HashSet<Guid> bound = currentProject.CollectorSystems.SelectMany(system => system.Inlets)
			.Where(inlet => inlet.Binding != null)
			.Select(inlet => inlet.Binding.RunnerId)
			.ToHashSet();
		CadRunner[] eligible = currentProject.Runners.Where(runner => !bound.Contains(runner.Id))
			.ToArray();
		float dialogHeight = Math.Max(180, 116 + eligible.Length * 28);
		Panel dialog = new()
		{
			ID = "collectorRunnerChecklist",
			Position = Absolute((window.Width - 420) * 0.5f, (window.Height - dialogHeight) * 0.5f),
			Size = new Vector2(420, dialogHeight),
			Variant = PanelVariant.Dark,
		};
		dialog.AddChild(new Label("SELECT COLLECTOR RUNNERS")
		{
			Position = new Vector2(20, 18),
			Size = new Vector2(370, 28),
		});
		List<(CadRunner Runner, CheckBox Check)> choices = new();
		for (int index = 0; index < eligible.Length; ++index)
		{
			CheckBox check = new(eligible[index].Name)
			{
				Position = new Vector2(24, 58 + index * 28),
				Size = new Vector2(360, 24),
				IsChecked = true,
			};
			choices.Add((eligible[index], check));
			dialog.AddChild(check);
		}
		Button create = new()
		{
			Position = new Vector2(204, dialogHeight - 52),
			Size = new Vector2(92, 32),
			Text = "Create",
		};
		create.OnButtonPressed += (_, button, _) =>
		{
			if (button != global::FishUI.FishMouseButton.Left)
			{
				return;
			}
			Guid[] selected = choices.Where(choice => choice.Check.IsChecked)
				.Select(choice => choice.Runner.Id)
				.ToArray();
			ui.RemoveControl(dialog);
			AddCollectorRequested?.Invoke(selected);
		};
		dialog.AddChild(create);
		Button cancel = new()
		{
			Position = new Vector2(306, dialogHeight - 52),
			Size = new Vector2(92, 32),
			Text = "Cancel",
		};
		cancel.OnButtonPressed += (_, button, _) =>
		{
			if (button == global::FishUI.FishMouseButton.Left)
			{
				ui.RemoveControl(dialog);
			}
		};
		dialog.AddChild(cancel);
		ui.AddControl(dialog);
		ui.SetModalControl(dialog);
	}
}

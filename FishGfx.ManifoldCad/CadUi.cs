using System.Numerics;
using FishGfx.Cad;
using FishGfx.FishUI;
using FishGfx.Graphics;
using FishUI.Controls;
using FishUIRuntime = global::FishUI.FishUI;

namespace FishGfx.ManifoldCad;

internal sealed partial class CadUi : IDisposable
{
	private readonly RenderWindow window;
	private readonly FishUIGraphicsBackend graphics;
	private readonly FishUIInputAdapter input;
	private readonly FishUIRuntime ui;

	private readonly Panel modelPanel;
	private readonly Panel inspectorPanel;
	private readonly TreeView modelTree;
	private readonly Label inspectorTitle;
	private readonly Button fillets = new() { Position = new Vector2(16, 350), Size = new(280, 34) };
	private readonly Label filletRadius = new("") { Position = new Vector2(16, 392), Size = new(284, 25) };
	private readonly Button filletLimit = new() { Position = new Vector2(16, 420), Size = new(284, 25) };
	internal event Action FilletsRequested;
	internal event Action ShowFilletRequested;
	internal void UpdateFillets(bool enabled, string summary, FlangeFinish finish)
	{
		fillets.Text = enabled ? "Outside flange fillets   [ON]" : "Outside flange fillets   [OFF]";
		filletRadius.Text = enabled ? summary : "STEP exports separate parts";
		filletLimit.Disabled = finish == null;
		filletLimit.Text = finish == null ? "Minimum flat    0.5 mm" :
			$"Show port {finish.Port}   /   {finish.LimitingFeature}";
	}
	private readonly Textbox mateName;
	private readonly Textbox runnerName;
	private readonly NumericUpDown[] translation = new NumericUpDown[3];
	private readonly NumericUpDown[] rotation = new NumericUpDown[3];
	private readonly NumericUpDown[] parameters = new NumericUpDown[6];
	private readonly Label[] parameterLabels = new Label[6];
	private bool collectorEditing;
	private ManifoldProject currentProject;
	private bool synchronizing;
	private bool controlsReady;
	private bool disposed;

	internal CadUi(RenderWindow window)
	{
		this.window = window ?? throw new ArgumentNullException(nameof(window));
		graphics = new FishUIGraphicsBackend(window);
		input = new FishUIInputAdapter(window);
		input.Enabled = true;
		global::FishUI.FishUISettings settings = new();
		ui = new FishUIRuntime(settings, graphics, input, new NullFishUIEvents(), graphics.FileSystem);
		ui.Init();
		settings.LoadTheme("data/themes/gwen.yaml");
		settings.ImgTreeBackground = null;
		settings.CurrentTheme.Colors.Background = new global::FishUI.FishColor(23, 30, 39);
		settings.CurrentTheme.Colors.Foreground = new global::FishUI.FishColor(216, 225, 233);
		settings.CurrentTheme.Colors.Accent = new global::FishUI.FishColor(156, 98, 21);

		commands["Import STEP"] = () => OpenFile("*.step", FilePickerMode.Open, ImportRequested);
		commands["Replace"] = () => OpenFile("*.step", FilePickerMode.Open, ReplaceRequested);
		commands["Open Project"] = () => OpenFile("*.fgcad", FilePickerMode.Open, OpenProjectRequested);
		commands["Save Project"] = () => OpenFile("*.fgcad", FilePickerMode.Save, SaveProjectRequested);
		commands["Export Fit Study STEP"] = () => OpenFile("*.step", FilePickerMode.Save, FitStudyRequested, FitStudyName);
		commands["Export STEP"] = () => OpenFile("*.step", FilePickerMode.Save, ExportRequested);
		commands["Export Gas"] = () => OpenFile("*.step", FilePickerMode.Save, ExportGasRequested);
		commands["Export CFD"] = () => OpenFile("*.fggas", FilePickerMode.Save, ExportCfdRequested);
		commands["Fit"] = () => FitRequested?.Invoke();
		commands["Ortho"] = () => OrthographicRequested?.Invoke();
		commands["Top"] = () => ViewRequested?.Invoke(CadStandardView.Top);
		commands["Front"] = () => ViewRequested?.Invoke(CadStandardView.Front);
		commands["Right"] = () => ViewRequested?.Invoke(CadStandardView.Right);
		commands["Gizmo"] = () => GizmoModeRequested?.Invoke();
		commands["Pick Ray"] = () => PickingRayDebugRequested?.Invoke();
		commands["Add Node"] = () => AddNodeRequested?.Invoke();
		commands["Row"] = () => CollectorPresetRequested?.Invoke(CollectorLayoutPreset.Row);
		commands["Circular"] = () => CollectorPresetRequested?.Invoke(CollectorLayoutPreset.Radial);
		commands["Staggered"] = () => CollectorPresetRequested?.Invoke(CollectorLayoutPreset.Staggered);
		modelPanel = new Panel
		{
			ID = "cadModelPanel",
			Position = Absolute(0, CadLayout.ToolbarHeight),
			Size = new Vector2(CadLayout.LeftWidth, window.Height - CadLayout.ToolbarHeight),
			Variant = PanelVariant.Dark,
		};
		modelPanel.AddChild(new Label("MODEL / MATES")
		{
			Position = new Vector2(16, 14),
			Size = new Vector2(220, 26),
		});
		modelTree = new TreeView
		{
			Position = new Vector2(16, 50),
			Size = new Vector2(224, 480),
			ShowLines = true,
		};
		modelTree.OnNodeSelected += (_, node) =>
		{
			if (node.UserData is TreeIdentity identity)
			{
				switch (identity.Kind)
				{
					case TreeIdentityKind.Reference:
						ShowReference(true);
						break;
					case TreeIdentityKind.Part:
						PartSelected?.Invoke(identity.Id);
						break;
					case TreeIdentityKind.Mate:
						MateSelected?.Invoke(identity.Id);
						break;
					case TreeIdentityKind.Runner:
						RunnerSelected?.Invoke(identity.Id);
						break;
					case TreeIdentityKind.Turbo:
						TurboSelected?.Invoke(identity.Id);
						break;
					case TreeIdentityKind.Collector:
						CollectorSelected?.Invoke(identity.Id);
						break;
					case TreeIdentityKind.CollectorInlet:
						CollectorInletSelected?.Invoke(identity.Id);
						break;
				}
			}
		};
		modelPanel.AddChild(modelTree);

		Button addRunner = new() { Position = new Vector2(16, 540), Size = new Vector2(108, 32), Text = "Add Runner" };
		addRunner.OnButtonPressed += (_, button, _) =>
		{
			if (button == global::FishUI.FishMouseButton.Left)
				AddRunnerRequested?.Invoke();
		};
		modelPanel.AddChild(addRunner);
		Button deleteRunner = new() { Position = new Vector2(132, 540), Size = new Vector2(108, 32), Text = "Delete Runner" };
		deleteRunner.OnButtonPressed += (_, button, _) =>
		{
			if (button == global::FishUI.FishMouseButton.Left)
				DeleteRunnerRequested?.Invoke();
		};
		modelPanel.AddChild(deleteRunner);
		Button addCollector = new()
		{
			Position = new Vector2(16, 580),
			Size = new Vector2(108, 32),
			Text = "Add Collector",
		};
		addCollector.OnButtonPressed += (_, button, _) =>
		{
			if (button == global::FishUI.FishMouseButton.Left)
				OpenCollectorRunnerChecklist();
		};
		modelPanel.AddChild(addCollector);
		Button deleteCollector = new()
		{
			Position = new Vector2(132, 580),
			Size = new Vector2(108, 32),
			Text = "Delete Collector",
		};
		deleteCollector.OnButtonPressed += (_, button, _) =>
		{
			if (button == global::FishUI.FishMouseButton.Left)
				DeleteCollectorRequested?.Invoke();
		};
		modelPanel.AddChild(deleteCollector);
		runnerName = new Textbox
		{
			Position = new Vector2(16, 660),
			Size = new Vector2(224, 28),
			Placeholder = "Runner name",
		};
		runnerName.OnTextChanged += (_, text) =>
		{
			if (!synchronizing)
			{
				if (currentProject?.View.ActiveCollectorSystemId.HasValue == true
					&& !currentProject.View.ActiveCollectorInletId.HasValue)
				{
					CollectorNameChanged?.Invoke(text);
				}
				else
				{
					RunnerNameChanged?.Invoke(text);
				}
			}
		};
		modelPanel.AddChild(runnerName);
		mateName = new Textbox
		{
			Position = new Vector2(16, 624),
			Size = new Vector2(224, 28),
			Placeholder = "Mate name",
		};
		mateName.OnTextChanged += (_, text) =>
		{
			if (!synchronizing)
			{
				MateNameChanged?.Invoke(text);
			}
		};
		modelPanel.AddChild(mateName);
		Button createMate = new()
		{
			Position = new Vector2(16, 696),
			Size = new Vector2(224, 34),
			Text = "Create / Rebind Mate",
		};
		createMate.OnButtonPressed += (_, button, _) =>
		{
			if (button == global::FishUI.FishMouseButton.Left)
			{
				CreateMateRequested?.Invoke();
			}
		};
		modelPanel.AddChild(createMate);
		Button flipMate = new()
		{
			Position = new Vector2(16, 738),
			Size = new Vector2(224, 34),
			Text = "Flip Mate Axis",
		};
		flipMate.OnButtonPressed += (_, button, _) =>
		{
			if (button == global::FishUI.FishMouseButton.Left)
			{
				FlipMateRequested?.Invoke();
			}
		};
		modelPanel.AddChild(flipMate);
		Button rebuildExact = new()
		{
			Position = new Vector2(16, 780),
			Size = new Vector2(108, 34),
			Text = "Rebuild Exact",
		};
		rebuildExact.OnButtonPressed += (_, button, _) =>
		{
			if (button == global::FishUI.FishMouseButton.Left)
			{
				RebuildExactRequested?.Invoke();
			}
		};
		modelPanel.AddChild(rebuildExact);
		Button saveDraft = new()
		{
			Position = new Vector2(132, 780),
			Size = new Vector2(108, 34),
			Text = "Save Draft",
		};
		saveDraft.OnButtonPressed += (_, button, _) =>
		{
			if (button == global::FishUI.FishMouseButton.Left)
			{
				OpenFile("*.fgcad", FilePickerMode.Save, SaveDraftRequested);
			}
		};
		modelPanel.AddChild(saveDraft);
		ui.AddControl(modelPanel);

		inspectorPanel = new Panel
		{
			ID = "cadInspectorPanel",
			Position = Absolute(window.Width - CadLayout.RightWidth, CadLayout.ToolbarHeight),
			Size = new Vector2(CadLayout.RightWidth, window.Height - CadLayout.ToolbarHeight),
			Variant = PanelVariant.Dark,
		};
		inspectorTitle = new Label("INSPECTOR")
		{
			Position = new Vector2(16, 14),
			Size = new Vector2(280, 28),
		};
		inspectorPanel.AddChild(inspectorTitle);
		CreateTransformControls();
		placementControls = inspectorPanel.GetAllChildren(false).Where(c => c != inspectorTitle).ToArray();
		fillets.OnButtonPressed += (_, button, _) =>
		{
			if (button == global::FishUI.FishMouseButton.Left) FilletsRequested?.Invoke();
		};
		filletLimit.OnButtonPressed += (_, button, _) =>
		{
			if (button == global::FishUI.FishMouseButton.Left) ShowFilletRequested?.Invoke();
		};
		inspectorPanel.AddChild(fillets);
		inspectorPanel.AddChild(filletRadius);
		inspectorPanel.AddChild(filletLimit);
		CreateParameterControls();
		CreateOutletSelector();
		ui.AddControl(inspectorPanel);

		CreateReferenceControls();
		CreateCurvePanel();
		CreateTurboPanel();
		foreach (var panel in new[] { modelPanel, inspectorPanel, referencePanel, curvePanel, turboPanel })
		{
			panel.Visible = false;
			panel.Color = new global::FishUI.FishColor(37, 46, 57, 248);
			foreach (var control in panel.GetAllChildren(false))
			{
				if (control is NumericUpDown number)
					number.InternalTextbox.Color = new global::FishUI.FishColor(58, 71, 86);
				if (control is Textbox or Button) control.Color = new global::FishUI.FishColor(65, 78, 93);
				if (control is Label or Button)
					control.SetColorOverride("Text", new global::FishUI.FishColor(219, 228, 238));
				if (panel == modelPanel && control.Position.Y >= 540)
					modelOffsets.Add((control, control.Position.Y - 480));
			}
		}
		commands["Rebuild"] = () => RebuildExactRequested?.Invoke();
		commands["Save Draft"] = () => OpenFile("*.fgcad", FilePickerMode.Save, SaveDraftRequested);
		Resize(window.Width, window.Height);
		window.Resized += OnResize;
	}

	internal event Action<string> ImportRequested;

	internal event Action<string> ReplaceRequested;

	internal event Action<string> OpenProjectRequested;

	internal event Action<string> SaveProjectRequested;

	internal event Action<string> SaveDraftRequested;

	internal event Action<string> ExportRequested;

	internal event Action<string> ExportGasRequested;
	internal event Action<string> ExportCfdRequested;

	internal event Action RebuildExactRequested;

	internal event Action CreateMateRequested;

	internal event Action FlipMateRequested;

	internal event Action<string> MateNameChanged;

	internal event Action<CadPoint3, CadPoint3> TransformChanged;

	internal event Action<int, double> NodeParameterChanged;
	internal event Action<int, double> CollectorParameterChanged;

	internal event Action FitRequested;

	internal event Action OrthographicRequested;

	internal event Action<CadStandardView> ViewRequested;
	internal event Action GizmoModeRequested;
	internal event Action PickingRayDebugRequested;
	internal event Action AddNodeRequested;
	internal event Action AddRunnerRequested;
	internal event Action DeleteRunnerRequested;
	internal event Action<IReadOnlyList<Guid>> AddCollectorRequested;
	internal event Action DeleteCollectorRequested;
	internal event Action<CollectorLayoutPreset> CollectorPresetRequested;
	internal event Action<string> RunnerNameChanged;
	internal event Action<string> CollectorNameChanged;
	internal event Action<Guid> PartSelected;
	internal event Action<Guid> MateSelected;
	internal event Action<Guid> RunnerSelected;
	internal string FitStudyName { get; set; }
	internal event Action<string> FitStudyRequested;
	internal event Action<Guid> CollectorSelected;
	internal event Action<Guid> CollectorInletSelected;

	internal bool InteractionEnabled
	{
		get => input.Enabled;
		set => input.Enabled = value;
	}

	internal void BeginFrame()
	{
		controlsReady = false;
		input.BeginFrame();
	}

	internal void Update(float deltaTime, float time, bool menuCapturedInput)
	{
		if (!HasPanels) return;

		// TickUpdate prepares the draw list even when the HUD owns the opening click.
		bool enabled = input.Enabled;
		if (menuCapturedInput) input.Enabled = false;
		try
		{
			ui.TickUpdate(deltaTime, time);
			controlsReady = true;
		}
		finally
		{
			input.Enabled = enabled;
		}
	}

	internal void Render(RenderPass pass, float deltaTime, float time)
	{
		// Selection can reveal a panel after this frame's UI update.
		if (!controlsReady || !HasPanels) return;
		using (graphics.UseRenderPass(pass, pass.View, pass.State))
		{
			var font = ui.Settings.FontTextboxDefault;
			var previous = font.Color;
			if (!Modal) font.Color = new global::FishUI.FishColor(224, 232, 241);
			try { ui.TickDraw(deltaTime, time); }
			finally { font.Color = previous; }
		}
	}

	internal void SetModel(
		ManifoldProject project,
		Guid? selectedPartId,
		Guid? selectedMateId,
		Guid? selectedRunnerId
	)
	{
		currentProject = project;
		modelTree.Nodes.Clear();
		TreeNode partsRoot = modelTree.AddNode("PARTS");
		partsRoot.IsExpanded = true;
		foreach (CadPart part in project.Parts)
		{
			TreeNode partNode = partsRoot.AddChild(part.Name, new TreeIdentity(TreeIdentityKind.Part, part.Id));
			partNode.IsExpanded = true;
			partNode.IsSelected = part.Id == selectedPartId;
			foreach (CadMate mate in project.Mates.Where(mate => mate.PartId == part.Id))
			{
				string state = mate.IsResolved ? "linked" : "UNRESOLVED";
				TreeNode mateNode = partNode.AddChild($"{mate.Name} [{state}]",
					new TreeIdentity(TreeIdentityKind.Mate, mate.Id));
				mateNode.IsSelected = mate.Id == selectedMateId;
			}
		}
		void AddRunner(TreeNode parent,CadRunner runner)
		{
			var state=runner.ExactBuild.IsCurrent?"":" *";
			var intent=runner.LengthIntent;
			var suffix=intent.Locked ? " [locked]" : intent.Extra>0 ? $" +{intent.Extra:0.#} mm" : "";
			var node=parent.AddChild($"{runner.Name}{suffix}{state}",new TreeIdentity(TreeIdentityKind.Runner,runner.Id));
			node.IsSelected=runner.Id==selectedRunnerId;
		}
		var bound=project.CollectorSystems.SelectMany(c=>c.Inlets).Select(x=>x.Binding?.RunnerId).ToHashSet();
		var free=project.Runners.Where(r=>!bound.Contains(r.Id)).ToList();
		if (free.Count>0)
		{
			var root=modelTree.AddNode("FREE RUNNERS");
			root.IsExpanded=true;
			foreach (var runner in free) AddRunner(root,runner);
		}
		TreeNode collectorsRoot = modelTree.AddNode("COLLECTORS");
		collectorsRoot.IsExpanded = true;
		foreach (CadCollectorSystem system in project.CollectorSystems)
		{
			TreeNode systemNode = collectorsRoot.AddChild(
				$"{system.Name} [{system.ExactBuild.Snapshot.Status.ToString().ToUpperInvariant()}]",
				new TreeIdentity(TreeIdentityKind.Collector, system.Id)
			);
			systemNode.IsExpanded = true;
			if(system.HasG25) systemNode.AddChild("PSR4849G turbo",new TreeIdentity(TreeIdentityKind.Turbo,system.Id));
			systemNode.IsSelected = system.Id == project.View.ActiveCollectorSystemId;
			foreach (CadCollectorInlet inlet in system.Inlets)
			{
				CadRunner member = project.Runners.FirstOrDefault(
					runner => runner.Id == inlet.Binding?.RunnerId);
				TreeNode inletNode = systemNode.AddChild(
					member==null ? $"{inlet.Name} (unbound)" : inlet.Name,
					new TreeIdentity(TreeIdentityKind.CollectorInlet, inlet.Id)
				);
				if (member!=null)
				{
					inletNode.IsExpanded=true;
					AddRunner(inletNode,member);
				}
				inletNode.IsSelected = inlet.Id == project.View.ActiveCollectorInletId;
			}
		}

		if (project.View.Reference is {} scan)
		{
			var root=modelTree.AddNode("REFERENCE");
			root.IsExpanded=true;
			root.AddChild(scan.Calibrated?"Calibrated scan":"Uncalibrated scan",new TreeIdentity(TreeIdentityKind.Reference,Guid.Empty));
		}

		synchronizing = true;
		mateName.Text = project.Mates.FirstOrDefault(mate => mate.Id == selectedMateId)?.Name ?? string.Empty;
		CadCollectorSystem selectedCollector = project.View.ActiveCollectorSystemId.HasValue
			&& !project.View.ActiveCollectorInletId.HasValue
			? project.CollectorSystems.FirstOrDefault(system =>
				system.Id == project.View.ActiveCollectorSystemId.Value)
			: null;
		runnerName.Placeholder = selectedCollector == null ? "Runner name" : "Collector name";
		runnerName.Text = selectedCollector?.Name
			?? project.Runners.FirstOrDefault(runner => runner.Id == selectedRunnerId)?.Name
			?? string.Empty;
		synchronizing = false;
	}

	internal void SetPart(CadPart part, CadPoint3 position, CadPoint3 eulerDegrees)
	{
		synchronizing = true;
		collectorEditing = false;
		Placement(true);
		inspectorTitle.Text = part == null ? "INSPECTOR" : "PART: " + part.Name;
		translation[0].Value = (float)position.X;
		translation[1].Value = (float)position.Y;
		translation[2].Value = (float)position.Z;
		rotation[0].Value = (float)eulerDegrees.X;
		rotation[1].Value = (float)eulerDegrees.Y;
		rotation[2].Value = (float)eulerDegrees.Z;
		synchronizing = false;
	}

	internal void SetNode(RunnerNode node, bool endpointConstrained = false)
	{
		synchronizing = true;
		collectorEditing = false;

		for (int index = 0; index < parameters.Length; index++)
		{
			parameters[index].Visible = false;
			parameterLabels[index].Visible = false;
			parameters[index].Disabled = false;
		}

		Placement(node == null);
		if (node != null)
		{
			inspectorTitle.Text = RunnerNodes.TryGet(node.DefinitionId, out RunnerNodeDefinition definition)
				? "NODE: " + definition.Title
				: "NODE: Missing definition";
			(string Name, string Label)[] fields = node.DefinitionId switch
			{
				RunnerNodes.StartRunner => new[] { ("wallThickness", "Mate wall mm") },
				RunnerNodes.Straight => new[] { ("length", "Length mm") },
				RunnerNodes.Bend => new[]
				{
					("radius", "Radius mm"),
					("angle", "Angle deg"),
					("rotation", "Rotation deg"),
				},
				RunnerNodes.CubicBezier => new[]
				{
					("startHandleLength", "P1 tangent mm"),
					("control2T", "P2 local T mm"),
					("endT", "P3 local T mm"),
				},
				RunnerNodes.CircularPipe => new[]
				{
					("outerDiameter", "Outer diameter mm"),
					("wallThickness", "Wall thickness mm"),
				},
				RunnerNodes.LoftTransition => new[]
				{
					("length", "Loft length mm"),
					("rotation", "Profile rotation deg"),
				},
				RunnerNodes.ClockingTransition => new[]
				{
					("length", "Clocking length mm"),
					("rotation", "Profile roll deg"),
				},
				_ => Array.Empty<(string, string)>(),
			};

			for (int index = 0; index < fields.Length; index++)
			{
				parameterLabels[index].Text = fields[index].Label;
				parameters[index].Disabled = endpointConstrained && index > 0;
				parameterLabels[index].Visible = true;
				parameters[index].Visible = true;
				parameters[index].Value = node.Properties.TryGetValue(fields[index].Name, out string text)
					&& float.TryParse(text, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float value)
					? value
					: 0;
			}
		}

		synchronizing = false;
	}

	internal void SetBezierDraft(BezierDraftState draft, RunnerPathPointKind pointKind)
	{
		ArgumentNullException.ThrowIfNull(draft);
		synchronizing = true;
		(string Label, double Value)[] fields = pointKind switch
		{
			RunnerPathPointKind.Control1 => new[]
			{
				("P1 tangent mm", draft.StartHandleLength),
			},
			RunnerPathPointKind.Control2 => new[]
			{
				("P2 local T mm", draft.Control2Local.X),
				("P2 local U mm", draft.Control2Local.Y),
				("P2 local V mm", draft.Control2Local.Z),
			},
			RunnerPathPointKind.End => new[]
			{
				("P3 local T mm", draft.EndLocal.X),
				("P3 local U mm", draft.EndLocal.Y),
				("P3 local V mm", draft.EndLocal.Z),
			},
			_ => Array.Empty<(string, double)>(),
		};
		for (int index = 0; index < parameters.Length; ++index)
		{
			bool visible = index < fields.Length;
			parameterLabels[index].Visible = visible;
			parameters[index].Visible = visible;
			if (visible)
			{
				parameterLabels[index].Text = fields[index].Label;
				parameters[index].Value = (float)fields[index].Value;
			}
		}
		synchronizing = false;
	}

	internal void SetStatus(string text, bool error = false)
	{
		Status = text ?? string.Empty;
		Error = error;
	}

	public void Dispose()
	{
		if (disposed)
		{
			return;
		}

		disposed = true;
		window.Resized -= OnResize;
		input.Dispose();
		graphics.Dispose();
	}

	private void CreateTransformControls()
	{
		inspectorPanel.AddChild(new Label("Placement (mm / deg)")
		{
			Position = new Vector2(16, 58),
			Size = new Vector2(280, 24),
		});
		string[] labels = { "X", "Y", "Z", "RX", "RY", "RZ" };

		for (int index = 0; index < 6; index++)
		{
			int row = index % 3;
			float y = 92 + row * 38 + (index >= 3 ? 128 : 0);
			inspectorPanel.AddChild(new Label(labels[index])
			{
				Position = new Vector2(16, y + 4),
				Size = new Vector2(34, 24),
			});
			NumericUpDown field = new(0, -100000, 100000, index < 3 ? 1 : 5)
			{
				Position = new Vector2(54, y),
				Size = new Vector2(238, 28),
				DecimalPlaces = 2,
			};
			field.OnValueChanged += (_, _) => RaiseTransformChanged();
			inspectorPanel.AddChild(field);

			if (index < 3)
			{
				translation[index] = field;
			}
			else
			{
				rotation[index - 3] = field;
			}
		}
	}

	private void CreateParameterControls()
	{
		for (int index = 0; index < parameters.Length; index++)
		{
			int captured = index;
			float y = 354 + index * 55;
			parameterLabels[index] = new Label
			{
				Position = new Vector2(16, y),
				Size = new Vector2(280, 22),
				Visible = false,
			};
			parameters[index] = new NumericUpDown(0, -100000, 100000, 1)
			{
				Position = new Vector2(16, y + 25),
				Size = new Vector2(276, 28),
				DecimalPlaces = 2,
				Visible = false,
			};
			parameters[index].OnValueChanged += (_, value) =>
			{
				if (!synchronizing)
				{
					if (PendingPipe != null)
					{
						UpdatePipe(captured, value);
					}
					else if (collectorEditing)
					{
						CollectorParameterChanged?.Invoke(captured, value);
					}
					else
					{
						NodeParameterChanged?.Invoke(captured, value);
					}
				}
			};
			inspectorPanel.AddChild(parameterLabels[index]);
			inspectorPanel.AddChild(parameters[index]);
		}
	}

	private void RaiseTransformChanged()
	{
		if (synchronizing)
		{
			return;
		}

		TransformChanged?.Invoke(
			new CadPoint3(translation[0].Value, translation[1].Value, translation[2].Value),
			new CadPoint3(rotation[0].Value, rotation[1].Value, rotation[2].Value)
		);
	}

	private Panel newProjectDialog;
	private Action startNewProject;

	internal void ConfirmNewProject(bool keepScan, Action start)
	{
		if (Modal) return;
		var dialog = new Panel
		{
			Position = Absolute((window.Width - 462)/2f, (window.Height - 188)/2f),
			Size = new Vector2(462,188), Variant = PanelVariant.Dark,
		};
		void Line(string text, int y) => dialog.AddChild(new Label(text)
		{
			Position = new Vector2(20,y), Size = new Vector2(422,24)
		});
		Line("START A NEW PROJECT?",16);
		Line("Clear all parts, runners and collectors?",52);
		Line(keepScan ? "The reference mesh will stay in place." : "The new workspace will be empty.",76);
		Line("Unsaved changes will be lost.",100);
		void Choice(string text, int x, bool confirm)
		{
			var button = new Button { Text = text, Position = new Vector2(x,136), Size = new Vector2(132,32) };
			button.OnButtonPressed += (_,mouse,_) =>
			{
				if (mouse == global::FishUI.FishMouseButton.Left) CloseNewProject(confirm);
			};
			dialog.AddChild(button);
		}
		Choice("Cancel",168,false);
		Choice("Start New",310,true);
		newProjectDialog = dialog;
		startNewProject = start;
		ui.AddControl(dialog);
		ui.SetModalControl(dialog);
	}

	internal void CloseNewProject(bool confirm)
	{
		if (newProjectDialog == null) return;
		var start = startNewProject;
		ui.RemoveControl(newProjectDialog);
		newProjectDialog = null;
		startNewProject = null;
		if (confirm) start();
	}

	private void OpenFile(string filter, FilePickerMode mode, Action<string> callback,string suggested=null)
	{
		FilePickerDialog dialog = new(mode, graphics.FileSystem, Environment.CurrentDirectory, filter)
		{
			Position = Absolute((window.Width - 500) * 0.5f, (window.Height - 400) * 0.5f),
		};
		if(suggested!=null) dialog.FileName=suggested;
		dialog.OnFileConfirmed += (_, path) => callback?.Invoke(path);
		ui.AddControl(dialog);
		ui.SetModalControl(dialog);
	}

	private void OnResize(object sender, WindowResizeEventArgs args)
	{
		if (newProjectDialog != null)
			newProjectDialog.Position = Absolute((window.Width - 462)/2f, (window.Height - 188)/2f);
		Resize(args.Width, args.Height);
	}

	private void Resize(int width, int height)
	{
		ui.Resized(width, height);
		modelTree.Size = new Vector2(224, Math.Clamp(height - 400, 110, 480));
		foreach (var (control, offset) in modelOffsets) control.Position = new Vector2(control.Position.X, offset + modelTree.Size.Y);
		modelPanel.Size = new Vector2(CadLayout.LeftWidth, height - CadLayout.ToolbarHeight);
		turboPanel.Position = Absolute(width - CadLayout.RightWidth, CadLayout.ToolbarHeight);
		curvePanel.Position = Absolute(width - CadLayout.RightWidth, CadLayout.ToolbarHeight);
		referencePanel.Position = Absolute(width - CadLayout.RightWidth, CadLayout.ToolbarHeight);
		inspectorPanel.Position = Absolute(width - CadLayout.RightWidth, CadLayout.ToolbarHeight);
	}

	private static global::FishUI.FishUIPosition Absolute(float x, float y)
	{
		return new global::FishUI.FishUIPosition(global::FishUI.PositionMode.Absolute, new Vector2(x, y));
	}
}

internal enum CadStandardView
{
	Top,
	Bottom,
	Front,
	Back,
	Left,
	Right,
	Isometric,
}

internal enum TreeIdentityKind
{
	Reference,
	Part,
	Mate,
	Runner,
	Collector,
	Turbo,
	CollectorInlet,
}

internal readonly record struct TreeIdentity(TreeIdentityKind Kind, Guid Id);

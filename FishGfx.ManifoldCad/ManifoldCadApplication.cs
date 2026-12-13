using System.Collections.Concurrent;
using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using FishGfx.Cad;
using FishGfx.Formats;
using FishGfx.Game;
using FishGfx.Graphics;
using FishGfx.Im3d;

namespace FishGfx.ManifoldCad;

internal sealed partial class ManifoldCadApplication : IDisposable
{
	private const int InitialWidth = 1600;
	private const int InitialHeight = 1000;
	private const double InteractiveLinearDeflection = 0.5;
	private const double InteractiveAngularDeflection = Math.PI / 12;
	private readonly bool autoMode;
	private readonly bool autoImport;
	private readonly Stopwatch timer = Stopwatch.StartNew();
	private readonly Dictionary<Guid, RunnerEvaluationResult> evaluations = new();
	private readonly Dictionary<Guid, string> runnerBuildErrors = new();
	private readonly ConcurrentQueue<Action> mainThreadActions = new();
	private readonly object regenerationLock = new();
	private readonly Dictionary<Guid, RegenerationRequest> pendingRegenerations = new();
	private readonly CancellationTokenSource regenerationCancellation = new();
	private readonly RunnerGraph emptyGraph = new();
	private RenderWindow window;
	private InputManager input;
	private CadUi ui;
	private CadViewport viewport;
	private CadNodeCanvas nodeCanvas;
	private GraphicsFont font;
	private Camera uiCamera;
	private CadDocument document;
	private ManifoldProject project = new();
	private RunnerEvaluationResult evaluation;
	private CadRunner ActiveRunner => project.ActiveRunner;
	private RunnerGraph ActiveGraph => ActiveRunner?.Graph ?? emptyGraph;
	private CadPart selectedPart;
	private CadMate selectedMate;
	private NativeTopologyDescriptor selectedTopology;
	private bool hasSelectedTopology;
	private float scrollDelta;
	private double previousTime;
	private bool disposed;
	private bool hudCapture;
	private bool autoFrameCaptured;
	private int autoRenderedFrames;
	private int autoVisibleSamples;
	private string autoScreenshotPath;
	private string[] bezierInspectorProperties = Array.Empty<string>();
	private CollectorDraftState collectorDraft;
	private PartTransformDraftState partDraft;
	private Task regenerationWorker;
	private bool regenerationWorkerRunning;
	private long projectEpoch;
	private readonly bool autoRoute;
	private readonly string routeArchive;

	internal ManifoldCadApplication(string[] args)
	{
		benchmark = args.Contains("--benchmark");
		int referenceArg = Array.IndexOf(args, "--reference-ply");
		if (referenceArg >= 0) referenceFixture = args[referenceArg + 1];
		autoDraw = args.Contains("--auto-draw");
		autoCurves = args.Contains("--auto-curves");
		int routeArg = Array.IndexOf(args,"--auto-route");
		autoRoute = routeArg >= 0;
		if (autoRoute && routeArg+1 < args.Length && args[routeArg+1].EndsWith(".fgcad",StringComparison.OrdinalIgnoreCase))
			routeArchive = Path.GetFullPath(args[routeArg+1]);
		int turboArg=Array.IndexOf(args,"--auto-turbo");
		autoTurbo=turboArg>=0;
		if(autoTurbo && turboArg+1<args.Length && args[turboArg+1].EndsWith(".fgcad",StringComparison.OrdinalIgnoreCase))
			turboArchive=Path.GetFullPath(args[turboArg+1]);
		autoBuilder = autoTurbo || autoRoute || autoDraw || autoCurves || args.Contains("--auto-builder");
		autoImport = args.Contains("--auto-import");
		autoMode = autoImport || autoBuilder || benchmark || args.Contains("--auto", StringComparer.OrdinalIgnoreCase);
	}

	internal void Run()
	{
		if (!autoMode) ReadRecent();
		window = new RenderWindow(benchmark ? 1920 : InitialWidth, benchmark ? 1080 : InitialHeight, "FishGfx Parametric Manifold CAD", true);
		input = new InputManager(window);
		ui = new CadUi(window);
		viewport = new CadViewport(window.Graphics) { Builder = builder };
		nodeCanvas = new CadNodeCanvas();
		font = new TrueTypeFont(Path.Combine(AppContext.BaseDirectory, "data", "fonts", "Consolas-Regular.ttf"));
		uiCamera = new Camera();
		ConfigureUiCamera(window.Width, window.Height);
		document = CadDocument.CreateAsync().GetAwaiter().GetResult();
		window.Scrolled += OnScroll;
		window.Resized += OnResize;
		WireEvents();
		if (autoMode && !autoImport)
		{
			if (autoBuilder || (benchmark && referenceFixture != null)) ConfigureBuilderFixture();
			else ConfigureAutomaticFixture();
		}

		evaluation = ActiveRunner != null
			? project.EvaluateRunnerAsync(document, ActiveRunner).GetAwaiter().GetResult()
			: null;
		RefreshUi();
		previousTime = timer.Elapsed.TotalSeconds;

		while (!window.IsCloseRequested)
		{
			if (benchmark) BeginBenchmarkFrame();
			input.BeginFrame();
			ui.BeginFrame();
			scrollDelta = 0;
			window.PollEvents();
			double now = timer.Elapsed.TotalSeconds;
			float deltaTime = (float)Math.Max(now - previousTime, 0);
			previousTime = now;
			Update(deltaTime, (float)now);
			Render(deltaTime, (float)now);

			if (benchmark ? EndBenchmarkFrame() : autoFrameCaptured && !HasPendingRegeneration())
			{
				ValidateAutomaticFrame();
				window.IsCloseRequested = true;
			}
		}
	}

	public void Dispose()
	{
		if (disposed)
		{
			return;
		}

		disposed = true;
		builder.Routing?.Invalidate();
		optimization?.Cancel();
		turboScan.Dispose();
		optimization?.Dispose();
		lock (regenerationLock)
		{
			pendingRegenerations.Clear();
		}
		regenerationCancellation.Cancel();
		try
		{
			regenerationWorker?.GetAwaiter().GetResult();
		}
		catch (OperationCanceledException)
		{
			// Cancellation is the expected shutdown path for queued regeneration.
		}
		regenerationCancellation.Dispose();

		if (window != null)
		{
			window.Scrolled -= OnScroll;
			window.Resized -= OnResize;
		}

		loadingScan?.Dispose();
		currentScan?.Dispose();
		document?.Dispose();
		viewport?.Dispose();
		font?.Dispose();
		ui?.Dispose();
		input?.Dispose();
		window?.Graphics.CollectGarbage();
		window?.Dispose();
	}

	private void WireEvents()
	{
		ui.ReferenceRequested += (path,relink) => TryOperation(() => StartScan(path,relink));
		ui.ScanCommand += command => TryOperation(() => ScanCommand(command));
		ui.ScanField += (field,value) => TryOperation(() => ScanField(field,value));
		ui.ImportRequested += ImportStep;
		ui.ReplaceRequested += ReplaceStep;
		ui.OpenProjectRequested += OpenProject;
		ui.SaveProjectRequested += SaveProject;
		ui.SaveDraftRequested += SaveDraft;
		ui.ExportRequested += ExportStep;
		ui.FitStudyRequested += path=>ExportMetal(path,true);
		ui.ExportGasRequested += ExportGasStep;
		ui.ExportCfdRequested += ExportGasPackage;
		ui.ShowFilletRequested += () => TryOperation(() =>
		{
			if (!FinishReady || builder.Active || viewport.Dragging != null) return;
			if (builder.Tool != BuildTool.Select) SwitchTool(BuildTool.Select);
			viewport.FrameCurve(finish.Nearest, 22);
			markFilletUntil = Environment.TickCount64 + 5000;
		});
		ui.FilletsRequested += () => TryOperation(() => SetFillets(!project.FlangeFillets, true));
		ui.RebuildExactRequested += () => TryOperation(RequestExactRebuild);
		ui.CreateMateRequested += CreateOrRebindMate;
		ui.FlipMateRequested += FlipMate;
		ui.MateNameChanged += RenameMate;
		ui.CollectorNameChanged += RenameCollector;
		ui.TransformChanged += TransformSelection;
		ui.NodeParameterChanged += ChangeNodeParameter;
		ui.CollectorParameterChanged += ChangeCollectorParameter;
		ui.CollectorOutletChanged += ChangeCollectorOutlet;
		ui.AddNodeRequested += () =>
		{
			if (ActiveRunner == null)
			{
				ui.SetStatus("Select or add a runner before adding graph nodes.");
				return;
			}

			nodeCanvas.OpenPalette(ActiveGraph, CadLayout.Graph(window.Width));
		};
		ui.AddRunnerRequested += AddRunner;
		ui.DeleteRunnerRequested += DeleteActiveRunner;
		ui.AddCollectorRequested += AddCollector;
		ui.DeleteCollectorRequested += DeleteActiveCollector;
		ui.CollectorPresetRequested += ApplyCollectorPreset;
		ui.RunnerNameChanged += RenameRunner;
		ui.PartSelected += SelectPart;
		ui.MateSelected += SelectMate;
		ui.RunnerSelected += SelectRunner;
		ui.CollectorSelected += SelectCollector;
		ui.TurboSelected += id => TryOperation(()=>OpenTurbo(id));
		ui.TurboCommand += action => TryOperation(()=>TurboAction(action));
		ui.TurboNumber += SetTurboNumber;
		ui.CollectorInletSelected += SelectCollectorInlet;
		ui.FitRequested += viewport.Fit;
		ui.OrthographicRequested += viewport.ToggleOrthographic;
		ui.ViewRequested += viewport.SetView;
		ui.GizmoModeRequested += () =>
		{
			bool rotating = viewport.ToggleGizmoMode();
			ui.SetStatus(rotating
				? "Rotation gizmo active: RGB uses world axes; the outer ring uses the camera-view axis. Rotation about the orange outlet tangent changes roll/profile clocking."
				: "Translation gizmo active: RGB uses world axes.");
		};
		ui.PickingRayDebugRequested += () =>
		{
			bool enabled = viewport.TogglePickingRayDebug();
			ui.SetStatus(enabled
				? "Pick-ray debug enabled; click in the model viewport."
				: "Pick-ray debug disabled.");
		};
		viewport.SelectionChanged += SelectViewportItem;
		viewport.GizmoDraftActivated += BeginGizmoDraft;
		viewport.GizmoPoseChanged += PreviewGizmoPose;
		viewport.GizmoCommitRequested += CommitGizmoDraft;
		viewport.GizmoDraftCancelled += () => CancelGizmoDraft();
		nodeCanvas.SelectionChanged += node =>
		{
			ShowNodeInspector(node);
			if (node != null && !autoMode && builder.Tool != BuildTool.CurveEdit) ui.Inspect(true);
			UpdateBezierEditor(node);
		};
		viewport.MoveCurve = (draft,kind,point) =>
		{
			if (Reviewing) return false;
			try { return MoveCurve(draft,kind,point); }
			catch (InvalidOperationException error) { ui.SetStatus(error.Message,true); return false; }
		};
		ui.AutoRouteRequested += () => TryOperation(() => BeginRouting(project.ActiveCollectorSystem));
		ui.CurveCommand += action => TryOperation(() => { if (builder.Routing != null) RouteAction(action); else CurveAction(action); });
		ui.CurveNumber += (i,v) => { if (builder.Routing != null) RouteNumber(i,v); else SetCurveNumber(i,v); };
		viewport.BezierCommitRequested += draft => TryOperation(() =>
		{
			try { CommitBezierDraft(draft); }
			catch { RestoreCommittedBezierDraft(); throw; }
		});
		viewport.BezierDraftCancelled += RestoreCommittedBezierDraft;
		viewport.BezierDraftPreviewChanged += ShowBezierDraftInInspector;
		viewport.CurveControlSelected += SelectCurveControl;
		nodeCanvas.GraphChanged += () =>
		{
			if (ActiveRunner != null)
			{
				CadCollectorSystem system = project.CollectorSystems.FirstOrDefault(candidate =>
					candidate.Inlets.Any(inlet => inlet.Binding?.RunnerId == ActiveRunner.Id));
				if (system == null)
				{
					ActiveRunner.CommitEdit();
				}
				else
				{
					system.CommitEdit();
				}
				RefreshCurveDisplayOverlay();
				RegenerateRunner(ActiveRunner);
			}
		};
		nodeCanvas.StatusChanged += ui.SetStatus;
	}

	private readonly record struct RightButton(bool Down, bool Pressed, bool Released);

	private void Update(float deltaTime, float time) => Update(deltaTime, time, input.MousePosition,
		new RightButton(input.IsMouseButtonDown(MouseButton.Right), input.WasMouseButtonPressed(MouseButton.Right),
			input.WasMouseButtonReleased(MouseButton.Right)));

	private void Update(float deltaTime, float time, Vector2 mouse, RightButton right)
	{
		while (mainThreadActions.TryDequeue(out Action action))
		{
			TryOperation(action);
		}

		PumpFinish();
		ui.UpdateFillets(project.FlangeFillets, FinishLabel, finish);
		PumpScan();
		if (!input.WasKeyPressed(Key.Escape)) ResumeInteraction();
		bool modal = ui.Modal;
		if (!input.IsMouseButtonDown(MouseButton.Left) && !right.Down
			&& !input.IsMouseButtonDown(MouseButton.Middle)) hudCapture = false;
		bool hudMenu = menu != null;
		bool blocked = HandleHud(mouse);
		bool planeKey = builder.Active && !ui.Typing && !modal && input.WasKeyPressed(Key.Tab);
		ui.Update(deltaTime, time, menuCapturedInput: hudMenu || menu != null);
		ui.UpdateTurboFocus(input.WasKeyPressed(Key.Enter) || input.WasKeyPressed(Key.NumpadEnter));
		ui.UpdateCurveFocus(input.WasKeyPressed(Key.Enter) || input.WasKeyPressed(Key.NumpadEnter));
		if (planeKey) ui.ClearFocus();
		if (!ui.TurboOpen && builder.Tool == BuildTool.CurveEdit && builder.Draft == null && !ui.Modal && menu == null)
			TryOperation(() => UpdatePrecision(mouse));
		blocked |= modal || ui.Modal;
		if (blocked && (input.WasMouseButtonPressed(MouseButton.Left) ||
			right.Pressed || input.WasMouseButtonPressed(MouseButton.Middle)))
			hudCapture = true;
		blocked |= hudCapture;
		CadRect viewportBounds = CadLayout.Viewport(window.Width, window.Height, builder.GraphOpen);
		CadRect graphBounds = CadLayout.Graph(window.Width);
		viewportBounds = viewport.InputPane(viewportBounds,mouse,!blocked && !viewport.EditingScan);
		blocked |= HandleCurveContext(viewportBounds, mouse, right, !blocked && viewportBounds.Contains(mouse));
		bool available = !blocked && viewportBounds.Contains(mouse);
		viewport.OnScroll(available ? scrollDelta : 0);
		viewport.Update(viewportBounds, input, mouse, deltaTime, blocked, right.Down);
		if (viewport.EditingScan)
		{
			if (available && input.WasMouseButtonPressed(MouseButton.Left))
				TryOperation(() => PickReference(viewportBounds, mouse));
			return;
		}
		if (builder.GraphOpen && !blocked && !ui.Typing && !builder.Active)
			nodeCanvas.Update(ActiveGraph, graphBounds, input, mouse, graphBounds.Contains(mouse) ? scrollDelta : 0);
		if (autoDraw)
		{
			viewport.ResetTubes();
			builder.ShowRunner(viewport);
		}
		else if (benchmark) BenchmarkPreview();
		else TryOperation(() => UpdateConstruction(viewportBounds, mouse, available));
	}

	private void Render(float deltaTime, float time, string diagnosticImage = null)
	{
		CadRect viewportBounds = CadLayout.Viewport(window.Width, window.Height, builder.GraphOpen);
		CadRect graphBounds = CadLayout.Graph(window.Width);
		RenderState overlayState = RenderState.Default with
		{
			CullMode = CullMode.None,
			DepthTestEnabled = false,
			DepthWriteEnabled = false,
		};

		using RenderFrame frame = window.Graphics.BeginFrame();
		viewport.LiveCurve = ReferenceEquals(viewport.Dragging,curveDrag) && curveDrag!=null ? curveSession : null;
		viewport.Turbos = project.View.ShowTurbos ? TurboPlacements().Where(p=>p.Settings.Visible).ToArray() : [];
		UpdateTurboAnalysis();
		UpdateTurboPanel();
		viewport.DesiredGap=project.CurveSettings.Clearance;
		viewport.RadiusTarget = project.CurveSettings.MinimumRadius;
		var images = viewport.Quad ? viewport.RenderPanels(frame,viewportBounds,nodeCanvas.SelectedNode?.Id) : null;
		RenderTarget viewportTarget = viewport.Quad ? null : viewport.Render(frame, viewportBounds, nodeCanvas.SelectedNode?.Id);

		using (RenderPass pass = frame.BeginPass(window.Graphics.Backbuffer, new RenderPassDescriptor
		{
			View = new RenderView(uiCamera),
			State = overlayState,
			ColorLoadAction = RenderLoadAction.Clear,
			DepthLoadAction = RenderLoadAction.Clear,
			StencilLoadAction = RenderLoadAction.Clear,
			ClearColor = new Color(15, 18, 22),
		}))
		{
			if (images!=null) viewport.DrawPanels(pass,images,viewportBounds);
			else pass.DrawTexturedRectangle(
				viewportBounds.X,
				viewportBounds.Y,
				viewportBounds.Width,
				viewportBounds.Height,
				0,
				1,
				1,
				0,
				Color.White,
				viewportTarget.ColorAttachments[0]
			);
			if (builder.GraphOpen) nodeCanvas.Render(pass, ActiveGraph, graphBounds, font, evaluation);
			if (builder.Tool == BuildTool.CurveEdit && !viewport.Quad) viewport.DrawCurveHandles(pass, viewportBounds);
			if (viewport.EditingScan) DrawLandmarks(pass, viewportBounds);
			if (Environment.TickCount64 < markFilletUntil && FinishReady && builder.Tool == BuildTool.Select)
			{
				var projected = viewport.Project(finish.Nearest);
				if (CadViewport.IsProjectedPointInClip(projected))
				{
					Vector2 pos = CadViewport.FromCameraPoint(viewportBounds, new(projected.X,projected.Y));
					pass.FillRectangle(pos.X-3,pos.Y-3,6,6,Accent);
					pass.FillRectangle(pos.X+10,pos.Y+8,137,24,Ink);
					pass.DrawText(font,pos+new Vector2(18,13),$"Flat {finish.Clearance:F3} mm",Accent,14);
				}
			}
			if (!ui.Modal && ui.TurboOpen) DrawTurboRings(pass);
			if (!ui.Modal) ui.Render(pass, deltaTime, time);
			DrawHud(pass);
			if (ui.Modal) ui.Render(pass, deltaTime, time);
		}

		if (diagnosticImage != null)
		{
			window.ReadPixels();
			CaptureScreenshot(Path.GetFullPath(diagnosticImage));
		}
		bool captureDue = benchmark ? autoRenderedFrames == 5
			: autoImport ? autoRenderedFrames == 1
			: autoTurbo ? autoRenderedFrames>=12 && (turboStatus!="Indexing scan..." && (currentScan?.State.Visible!=true || viewport.TurboHits is [{Preview:false},..]) || autoRenderedFrames>900) : time >= 2.5f;
		if (diagnosticImage == null && autoMode && captureDue && !autoFrameCaptured)
		{
			window.ReadPixels();
			autoVisibleSamples = CountVisibleSamples();
			string name = autoImport ? "builder-import.png"
				: autoCurves ? "builder-curves.png"
				: autoTurbo ? (turboArchive==null?"turbo-corsa.png":"turbo-archive.png")
				: autoRoute ? "builder-routing.png"
				: autoDraw ? "builder-draw.png"
				: autoBuilder ? "builder-exact.png"
				: "manifold-cad-auto.png";
			autoScreenshotPath = Path.GetFullPath(Path.Combine("artifacts", name));
			Directory.CreateDirectory(Path.GetDirectoryName(autoScreenshotPath));
			CaptureScreenshot(autoScreenshotPath);
			autoFrameCaptured = true;
		}

		frame.Present();

		if (autoMode && diagnosticImage == null)
		{
			autoRenderedFrames++;
		}
	}

	private void RefreshUi()
	{
		CadTransform? selectedPartDraftTransform = ResolvePartDraftTransform(selectedPart, partDraft);
		if (project.ActiveCollectorSystem is { CompactRadial: true } compact && project.View.ActiveCollectorInletId.HasValue)
			project.SetActiveCollector(compact.Id);
		viewport.SetMates(project);
		viewport.SetCollectors(project, evaluations);
		viewport.SyncCurves(project, evaluations);
		if (builder.Routing != null) return;
		if (project.ActiveCollectorSystem != null)
		{
			CadCollectorInlet activeInlet = project.ActiveCollectorSystem.Inlets.FirstOrDefault(
				inlet => inlet.Id == project.View.ActiveCollectorInletId);
			CadFrame frame = collectorDraft?.SystemId == project.ActiveCollectorSystem.Id
				&& collectorDraft.InletId == activeInlet?.Id
				? collectorDraft.Frame
				: activeInlet == null
					? project.ActiveCollectorSystem.OutletFrame
					: project.ActiveCollectorSystem.GetWorldInletFrame(activeInlet);
			viewport.SetSelectedFrame(
				project.ActiveCollectorSystem.Id,
				activeInlet?.Id,
				frame);
			if (collectorDraft?.SystemId == project.ActiveCollectorSystem.Id)
			{
				viewport.SetCollectorDraft(
					project.ActiveCollectorSystem,
					collectorDraft.InletId,
					collectorDraft.Frame,
					!collectorDraft.IsFeasible,
					evaluations,
					collectorDraft.BranchPaths);
			}
		}
		else
		{
			viewport.SetSelectedPart(
				selectedPart,
				selectedPartDraftTransform);
		}
		ui.SetModel(project, selectedPart?.Id, selectedMate?.Id, ActiveRunner?.Id);
		if (builder.Draft != null) return;
		if (project.ActiveCollectorSystem != null)
		{
			CadCollectorInlet inlet = project.ActiveCollectorSystem.Inlets.FirstOrDefault(
				item => item.Id == project.View.ActiveCollectorInletId);
			CadFrame frame = inlet?.LocalFrame ?? project.ActiveCollectorSystem.OutletFrame;
			ui.SetCollector(
				project.ActiveCollectorSystem,
				inlet,
				frame.Origin,
				frame.ToEulerDegrees()
			);
		}
		else
		{
			CadTransform displayTransform = selectedPartDraftTransform
				?? selectedPart?.Transform
				?? CadTransform.Identity;
			ui.SetPart(
				selectedPart,
				displayTransform.Translation,
				displayTransform.Rotation.ToEulerDegrees());
		}
		if (project.ActiveCollectorSystem == null || nodeCanvas.SelectedNode != null)
		{
			ShowNodeInspector(nodeCanvas.SelectedNode);
		}
		RefreshCurveDisplayOverlay();
	}

	internal static CadTransform? ResolvePartDraftTransform(
		CadPart part,
		PartTransformDraftState draft)
	{
		if (part == null || draft == null || draft.PartId != part.Id)
		{
			return null;
		}

		return draft.Transform;
	}

	private bool TryOperation(Action action)
	{
		try
		{
			action();
			return true;
		}
		catch (Exception exception)
		{
			ApplicationLog.Current?.Exception("CAD operation failed.", exception);
			ui.SetStatus(exception.Message, true);
			return false;
		}
	}

	private void OnScroll(object sender, ScrollEventArgs args) => scrollDelta += args.Offset.Y;

	private void OnResize(object sender, WindowResizeEventArgs args) => ConfigureUiCamera(args.Width, args.Height);

	private void ConfigureUiCamera(int width, int height) => uiCamera.SetOrthogonal(0, 0, width, height);
}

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
	private readonly Dictionary<(Guid SystemId, Guid RunnerId), RunnerFeature[]> collectorRunnerGeometry = new();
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

	internal ManifoldCadApplication(string[] args)
	{
		benchmark = args.Contains("--benchmark");
		int referenceArg = Array.IndexOf(args, "--reference-ply");
		if (referenceArg >= 0) referenceFixture = args[referenceArg + 1];
		autoDraw = args.Contains("--auto-draw");
		autoCurves = args.Contains("--auto-curves");
		autoBuilder = autoDraw || autoCurves || args.Contains("--auto-builder");
		autoImport = args.Contains("--auto-import");
		autoMode = autoImport || autoBuilder || benchmark || args.Contains("--auto", StringComparer.OrdinalIgnoreCase);
	}

	internal void Run()
	{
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
		ui.ExportGasRequested += ExportGasStep;
		ui.ExportCfdRequested += ExportGasPackage;
		ui.RebuildExactRequested += RequestExactRebuild;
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
		viewport.BezierCommitRequested += CommitBezierDraft;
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

	private void Update(float deltaTime, float time)
	{
		while (mainThreadActions.TryDequeue(out Action action))
		{
			TryOperation(action);
		}

		PumpScan();
		Vector2 mouse = input.MousePosition;
		bool modal = ui.Modal;
		if (!input.IsMouseButtonDown(MouseButton.Left) && !input.IsMouseButtonDown(MouseButton.Right)
			&& !input.IsMouseButtonDown(MouseButton.Middle)) hudCapture = false;
		bool hudMenu = menu != null;
		bool blocked = HandleHud(mouse);
		bool planeKey = builder.Active && !ui.Typing && !modal && input.WasKeyPressed(Key.Tab);
		ui.Update(deltaTime, time, menuCapturedInput: hudMenu || menu != null);
		if (planeKey) ui.ClearFocus();
		blocked |= modal || ui.Modal;
		if (blocked && (input.WasMouseButtonPressed(MouseButton.Left) ||
			input.WasMouseButtonPressed(MouseButton.Right) || input.WasMouseButtonPressed(MouseButton.Middle)))
			hudCapture = true;
		blocked |= hudCapture;
		CadRect viewportBounds = CadLayout.Viewport(window.Width, window.Height, builder.GraphOpen);
		CadRect graphBounds = CadLayout.Graph(window.Width);
		bool available = !blocked && viewportBounds.Contains(mouse);
		viewport.OnScroll(available ? scrollDelta : 0);
		viewport.Update(viewportBounds, input, mouse, deltaTime, blocked);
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
		RenderTarget viewportTarget = viewport.Render(frame, viewportBounds, nodeCanvas.SelectedNode?.Id);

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
			pass.DrawTexturedRectangle(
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
			if (builder.Tool == BuildTool.CurveEdit) viewport.DrawCurveHandles(pass, viewportBounds);
			if (viewport.EditingScan) DrawLandmarks(pass, viewportBounds);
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
			: time >= 2.5f;
		if (diagnosticImage == null && autoMode && captureDue && !autoFrameCaptured)
		{
			window.ReadPixels();
			autoVisibleSamples = CountVisibleSamples();
			string name = autoImport ? "builder-import.png"
				: autoCurves ? "builder-curves.png"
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

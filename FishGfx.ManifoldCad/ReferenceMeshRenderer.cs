using System.Collections.Concurrent;
using System.Diagnostics;
using System.Numerics;
using FishGfx.Cad;
using FishGfx.Graphics;
using FishGfx.Graphics.Drawables;

namespace FishGfx.ManifoldCad;

internal sealed class ReferenceMeshRenderer : IDisposable
{
	private readonly CancellationTokenSource cancellation = new();
	private readonly ConcurrentQueue<ReferenceLevel> ready = new();
	private readonly Mesh3D[] levels = new Mesh3D[3];
	private readonly Task worker;
	private readonly Camera screen = new();
	private RenderTarget layer;
	private ShaderProgram shader;
	private int uploaded;
	private long lastMotion;
	internal volatile CadTriangleBvh Proximity;
	internal ReferenceMeshState State;
	internal PlyReferenceLoader Source { get; private set; }
	internal Matrix4x4 Model => State.Model(Source.Center);
	internal bool Loaded => uploaded == levels.Length;
	internal bool Usable => uploaded > 0;
	internal string Progress => uploaded switch { 0 => "Indexing + interactive mesh", 1 => "Building medium detail", 2 => "Building high detail", _ => "" };

	internal ReferenceMeshRenderer(ReferenceMeshState state)
	{
		State = state;
		var token = cancellation.Token;
		worker = Task.Run(() =>
		{
			Source = new PlyReferenceLoader(state.SourcePath, token);
			ReferenceLevel coarse=null;
			for (int i = 0; i < levels.Length; i++)
			{
				var level=Source.Simplify(i,token);
				coarse ??= level;
				ready.Enqueue(level);
			}
			token.ThrowIfCancellationRequested();
			Proximity=new CadTriangleBvh(new CadTessellation
			{
				Vertices=coarse.Positions.Select(p=>new CadMeshVertex(p.X,p.Y,p.Z,0,0,1)).ToArray(),
				Indices=coarse.Indices, Faces=new[]{new CadFaceRange(1,null,0,coarse.Indices.Length)}
			});
		}, token);
	}

	// All GPU work stays on the render thread, at most one upload per frame.
	internal void Pump(GraphicsContext graphics)
	{
		if (worker.IsFaulted) worker.GetAwaiter().GetResult();
		if (!ready.TryDequeue(out var level)) return;
		shader ??= CreateShader(graphics);
		var mesh = graphics.CreateMesh3D(BufferUsage.Static);
		try
		{
			mesh.SetVertices(level.Positions);
			mesh.SetNormals(level.Normals);
			mesh.SetColors(level.Colors);
			mesh.SetElements(level.Indices);
			levels[uploaded++] = mesh;
		}
		catch { mesh.Dispose(); throw; }
	}

	internal void Motion() => lastMotion = Stopwatch.GetTimestamp();

	internal static int Detail(ReferenceQuality quality, double idleMs) => quality == ReferenceQuality.Adaptive
		? idleMs < 150 ? 0 : idleMs < 500 ? 1 : 2
		: (int)quality - 1;

	internal void Draw(RenderPass pass)
	{
		int detail = Detail(State.Quality, Stopwatch.GetElapsedTime(lastMotion).TotalMilliseconds);
		shader.SetUniform("xray", State.Display == ReferenceDisplay.XRay ? 1 : 0);
		using var model = pass.PushModel(Model);
		pass.DrawMesh(levels[Math.Clamp(detail, 0, uploaded - 1)], shader: shader);
	}

	internal void Prepare(GraphicsContext graphics, RenderFrame frame, RenderTarget target, Camera camera, RenderState state)
	{
		if (!State.Visible || State.Display == ReferenceDisplay.Solid) return;
		if (layer?.Width != target.Width || layer.Height != target.Height)
		{
			layer?.Dispose();
			layer = graphics.CreateRenderTarget(new RenderTargetDescriptor(target.Width, target.Height));
			screen.SetOrthogonal(0, 0, target.Width, target.Height);
		}
		using var pass = frame.BeginPass(layer, new RenderPassDescriptor
		{
			View = new RenderView(camera), State = state with { BlendEnabled = false },
			ColorLoadAction = RenderLoadAction.Clear, DepthLoadAction = RenderLoadAction.Clear,
			ClearColor = new Color(0, 0, 0, 0),
		});
		Draw(pass);
	}

	internal void Composite(RenderPass pass)
	{
		using var view = pass.PushView(new RenderView(screen));
		using var state = pass.PushState(pass.State with { BlendEnabled = true, DepthTestEnabled = false, DepthWriteEnabled = false });
		pass.DrawTexturedRectangle(0, 0, layer.Width, layer.Height, 0, 0, 1, 1,
			new Color(255, 255, 255, (byte)(255 * State.Opacity)), layer.ColorAttachments[0]);
	}

	private static ShaderProgram CreateShader(GraphicsContext graphics)
	{
		using var vs = graphics.CreateShaderStage(ShaderStageType.Vertex, """
			#version 330 core
			layout(location=0) in vec3 position;
			layout(location=1) in vec4 color;
			layout(location=3) in vec3 normal;
			uniform mat4 uModel, uView, uProjection;
			out vec3 rgb, n;
			void main() {
				gl_Position = uProjection * uView * uModel * vec4(position,1);
				n = mat3(uView * uModel) * normal;
				rgb = color.rgb;
			}
			""");
		using var fs = graphics.CreateShaderStage(ShaderStageType.Fragment, """
			#version 330 core
			in vec3 rgb, n;
			uniform int xray;
			out vec4 pixel;
			void main() {
				vec3 unit = n / max(length(n), 1e-12);
				float light = 0.53 + 0.56 * abs(dot(unit, normalize(vec3(-0.4,0.6,0.9))));
				float rim = pow(1.0 - abs(unit.z), 2.0);
				pixel = xray == 1 ? vec4(0.30,0.85,1.0,0.26+0.74*rim) : vec4(rgb*light,1.0);
			}
			""");
		return graphics.CreateShaderProgram(vs, fs);
	}

	private Task<TurboScanAnalysis.Samples> samples;
	private double sampleScale;
	private CancellationTokenSource sampling;
	internal Task<TurboScanAnalysis.Samples> TurboSamples()
	{
		if(samples!=null && sampleScale==State.Scale) return samples;
		sampleScale=State.Scale;
		sampling?.Cancel();
		sampling?.Dispose();
		sampling=new();
		var token=sampling.Token;
		float scale=(float)sampleScale;
		// Serialize readers so even a superseded scale job is joined before unmapping.
		samples=(samples??Task.FromResult<TurboScanAnalysis.Samples>(null)).ContinueWith(previous=>
		{
			_ = previous.Exception;
			token.ThrowIfCancellationRequested();
			return TurboScanAnalysis.Samples.Build(Source.TurboSamples(scale,token),scale);
		},CancellationToken.None,TaskContinuationOptions.None,TaskScheduler.Default);
		return samples;
	}

	public void Dispose()
	{
		cancellation.Cancel();
		foreach (var mesh in levels) mesh?.Dispose();
		layer?.Dispose();
		shader?.Dispose();
		// The worker can still be reading the map after an import was superseded.
		sampling?.Cancel();
		_ = Task.WhenAll(worker,samples??Task.CompletedTask).ContinueWith(t =>
		{
			_ = t.Exception;
			sampling?.Dispose();
			Source?.Dispose();
			cancellation.Dispose();
		}, CancellationToken.None, TaskContinuationOptions.ExecuteSynchronously, TaskScheduler.Default);
	}
}

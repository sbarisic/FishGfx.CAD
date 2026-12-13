using FishGfx.Cad;

namespace FishGfx.ManifoldCad;

internal sealed class CurveEditHistory
{
	internal sealed record Snapshot(Guid Id, RunnerGraph Graph, Dictionary<Guid, CurveRule> Rules, RunnerLengthIntent Intent)
	{
		internal static Snapshot Capture(CadRunner runner) => new(runner.Id, runner.Graph.DeepClone(), new(runner.CurveRules),runner.LengthIntent);
		internal long Bytes => 512 + Graph.Nodes.Sum(n => 512L + n.Properties.Sum(p => 120L + 2 * (p.Key.Length + p.Value.Length)))
			+ Graph.Connections.Count * 192L + Rules.Count * 160L;
		internal void Apply(CadRunner runner)
		{
			runner.Graph = Graph.DeepClone();
			runner.CurveRules = new(Rules);
			runner.LengthIntent = Intent;
		}
	}
	internal sealed record TurboEdit(Guid Id,double Inlet,double Compressor);
	internal sealed record State(Snapshot[] Items, Guid Runner, Guid? Node, RunnerPathPointKind? Handle, RoutingTransaction Route = null, bool? Fillets = null, TurboEdit Turbo = null)
	{
		internal long Bytes => Items.Sum(i => i.Bytes) + (Route == null ? 0 : 4096L + Route.Members.Length*2048L);
	}
	internal static State ForRoutes(RoutingTransaction tx) =>
		new(tx.Members.Select(r => new Snapshot(r.Id,r.Graph,r.CurveRules,r.LengthIntent)).ToArray(),tx.Active ?? Guid.Empty,null,null,tx);

	private sealed record ActionPair(State Before, State After, string Group)
	{
		internal long Bytes => Before.Bytes + After.Bytes;
	}
	private readonly List<ActionPair> actions = new();
	private int cursor;
	private long bytes;
	private long timestamp;
	private string identity;
	internal readonly Dictionary<Guid, Snapshot> Valid = new();
	internal static string Identity(ManifoldProject project) => string.Join("/", project.Runners.Select(r => $"{r.Id}:{r.EditRevision}")
		.Concat(project.CollectorSystems.Select(c => $"{c.Id}:{c.GenerationRevision}"))
		.Concat(project.Parts.Select(p => $"{p.Id}:{p.Transform}")).Concat(project.Mates.Select(m => $"{m.Id}:{m.LocalFrame}")));

	internal void Check(ManifoldProject project)
	{
		if (identity != null && identity != Identity(project)) Clear();
	}
	internal void Mark(ManifoldProject project) => identity = Identity(project);
	internal void Clear()
	{
		actions.Clear();
		Valid.Clear();
		identity = null;
		cursor = 0;
		bytes = 0;
	}

	internal void Record(State before, State after, string group = null)
	{
		while (actions.Count > cursor)
		{
			bytes -= actions[^1].Bytes;
			actions.RemoveAt(actions.Count - 1);
		}
		long now = Environment.TickCount64;
		if (group != null && cursor > 0 && actions[^1].Group == group && now - timestamp < 400)
		{
			before = actions[^1].Before;
			bytes -= actions[^1].Bytes;
			actions.RemoveAt(--cursor);
		}
		timestamp = now;
		var item = new ActionPair(before, after, group);
		actions.Add(item);
		cursor++;
		bytes += item.Bytes;
		while (actions.Count > 100 || bytes > 64L * 1024 * 1024)
		{
			bytes -= actions[0].Bytes;
			actions.RemoveAt(0);
			cursor--;
		}
	}

	internal State Step(bool redo)
	{
		timestamp = 0;
		if (redo) return cursor < actions.Count ? actions[cursor++].After : null;
		return cursor > 0 ? actions[--cursor].Before : null;
	}
}

internal sealed class CurveExpression(string text)
{
	private int pos;
	internal static double Parse(string input)
	{
		if (string.IsNullOrWhiteSpace(input) || input.Length > 128) throw new FormatException("Enter a dimension.");
		var parser = new CurveExpression(input);
		double value = parser.Sum();
		if (parser.pos != input.Length || !double.IsFinite(value) || Math.Abs(value) > 1e6)
			throw new FormatException("Check the dimension or expression.");
		return value;
	}
	private bool Take(char c)
	{
		while (pos < text.Length && char.IsWhiteSpace(text[pos])) pos++;
		if (pos == text.Length || text[pos] != c) return false;
		pos++;
		return true;
	}
	private double Sum()
	{
		double value = Product();
		while (true)
			if (Take('+')) value += Product();
			else if (Take('-')) value -= Product();
			else return value;
	}
	private double Product()
	{
		double value = Atom();
		while (true)
			if (Take('*')) value *= Atom();
			else if (Take('/')) value /= Atom();
			else return value;
	}
	private double Atom()
	{
		if (Take('-')) return -Atom();
		if (Take('+')) return Atom();
		if (Take('('))
		{
			double result = Sum();
			if (!Take(')')) throw new FormatException("Missing closing parenthesis.");
			return result;
		}
		int start = pos;
		while (pos < text.Length && (char.IsAsciiDigit(text[pos]) || text[pos] is '.' or ',')) pos++;
		return double.Parse(text[start..pos].Replace(',', '.'), System.Globalization.CultureInfo.InvariantCulture);
	}
}

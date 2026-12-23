// What `robot.d.ts` promises, made of one question to the program (`src/lib.rs`): ask({...}).
{
  const ask = what => {
    const answer = JSON.parse(__ask(JSON.stringify(what)));
    if (answer?.wrong) throw new Error(answer.wrong);
    return answer;
  };
  const look = (kind, name, t) => {
    const found = ask({ ask: "look", name, t })[kind];
    if (!found) throw new Error(`there is no ${kind} '${name}'`);
    return found;
  };
  const FULL = 1e9;                    // more than any string can pull
  const M_S = 0.15, RAD_S = Math.PI / 2;  // GUESS: how fast the palm goes and turns, if nothing is said

  globalThis.world = Object.freeze({
    time: () => ask({ ask: "time" }),
    names: () => ask({ ask: "list" }).parts,
    task: () => ask({ ask: "list" }).task,
    errand: () => ask({ ask: "list" }).errand,
    holds: () => ask({ ask: "list" }).holds,
    lost: () => ask({ ask: "list" }).lost,
    body: (name, t) => look("body", name, t),
    joint: (name, t) => look("joint", name, t),
    string: (name, t) => look("string", name, t),
    motor: (name, t) => look("motor", name, t).told,
    press: (by, on, t) => ask({ ask: "press", by, on, t }),
    doing: t => ask({ ask: "doing", t }),
    times: ({ from = 0, to = 1e9, every = 0 } = {}) => ask({ ask: "times", from, to, every }),
  });
  globalThis.robot = Object.freeze({
    wind: (string, share, newtons = FULL) => ask({ do: "wind", string, share, newtons }),
    pull: (string, newtons) => ask({ do: "pull", string, newtons }),
    turn: (motor, radians) => ask({ do: "turn", motor, radians }),
    go: ({ to = null, turn = null, m_s = M_S, rad_s = RAD_S }) => ask({ do: "go", body: "palm", to, turn, m_s, rad_s }),
    arrive: () => ask({ ask: "arrive" }),
    hold: (thing, by, newtons, tighten) => ask({ do: "hold", thing, by, newtons, tighten }),
    relax: () => ask({ do: "relax" }),
    way: ({ aims, touch = [], level = [], free = [0.03, 0.02], near = [0.008, -0.004], speed = 0.8 }) =>
      ask({ ask: "way", aims, touch, level, free, near, speed }),
    follow: way => ask({ do: "follow", way }),
    grab: thing => ask({ do: "grab", thing }),
    drop: () => ask({ do: "drop" }),
    still: on => ask({ do: "still", on }),
  });
  globalThis.run = seconds => ask({ ask: "run", seconds });
  globalThis.until = (is_true, at_most, every = 0.01) => {
    for (let i = Math.round(at_most / every); i > 0; i--) {
      if (is_true()) return true;
      run(every);
    }
    return is_true();
  };
  globalThis.print = (...what) => ask({ ask: "print", text: what.map(w => typeof w === "string" ? w : JSON.stringify(w, (_, v) => typeof v === "number" ? +v.toFixed(5) : v)).join(" ") });

  const short = v => typeof v === "number" ? +v.toPrecision(4) : v ?? "";
  globalThis.table = rows => {
    const names = [...new Set(rows.flatMap(Object.keys))];
    print([names, ...rows.map(row => names.map(name => Array.isArray(row[name]) ? row[name].map(short).join(" ") : short(row[name])))].map(line => line.join(",")).join("\n"));
  };
  globalThis.chart = (rows, { along = "t", panels, title = "", marks = [] } = {}) => {
    const numbers = [...new Set(rows.flatMap(Object.keys))].filter(name => name !== along && rows.some(row => typeof row[name] === "number"));
    const curve = name => {
      if (!numbers.includes(name)) throw new Error(`there are no numbers called '${name}', only ${numbers.join(", ")}`);
      return { name, y: rows.map(row => row[name] ?? null) };
    };
    const x = rows.map(row => row[along]);
    ask({ ask: "chart", title, along, x, panels: (panels ?? [numbers]).map(names => [names].flat().map(curve)), marks: marks.map(({ t, what }) => [t, what]) });
  };
  const SIDES = { side: [0, -1, 0.15], other_side: [0, 1, 0.15], front: [1, 0, 0.15], back: [-1, 0, 0.15], top: [0, 0, 1], below: [0, 0, -1], corner: [1, -1, 0.7] };
  globalThis.pictures = ({ at, from = ["corner"], away = 0.3, t = [world.time()], say = () => "", hide = [], trail = [], speed = [], forces = true }) => {
    const times = [t].flat(), one = !Array.isArray(from) || typeof from[0] === "number";
    const views = (one ? [from] : from).map(side => {
      const way = typeof side === "string" ? SIDES[side] : side;
      if (!way) throw new Error(`there is no side '${side}', only ${Object.keys(SIDES).join(", ")}, or a direction`);
      return { at: at ?? world.task()?.take ?? "hand", from: way, away };
    });
    const words = times.map(t => `${t.toFixed(2)} s ${world.doing(t)} ${say(t)}`);
    ask({ ask: "pictures", views, times, words, hide, trail, speed, forces });
  };

  // Every exported function in the library is wrapped in this, so that its calls are written down. `takes`: the names of what it
  // takes, and for the numbers given by name, which names there are.
  const inside = [];                   // the functions that are being carried out, and whether each has said what is done
  globalThis.doing = what => {
    if (inside.slice(0, -1).some(f => f.said)) return;
    if (inside.length) inside.at(-1).said = true;
    ask({ do: "doing", what });
  };
  const plain = v => ["number", "string", "boolean"].includes(typeof v);
  globalThis.__called = (name, takes, f) => (...given) => {
    const seen = {};
    given.forEach((value, i) => {
      const { named, name: as } = takes[i] ?? {};
      const wrong = named && value && Object.keys(value).find(key => !named.includes(key));
      if (wrong) throw new Error(`${name} takes no '${wrong}', only ${named.join(", ")}`);
      if (named) Object.assign(seen, value);
      else if (plain(value) && as) seen[as] = value;
    });
    ask({ ask: "called", name, with: seen });
    inside.push({ said: false });
    try { return f(...given); } finally { inside.pop(); ask({ ask: "returned" }); }
  };
}

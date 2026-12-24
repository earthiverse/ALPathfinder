import assert from "node:assert/strict";
import { readdirSync, readFileSync, renameSync, statSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { beforeEach, test } from "node:test";
import * as ALPathfinder from "../pkg/alpathfinder.js";

const pkgJsonUrl = new URL("../pkg/package.json", import.meta.url);
const pkgDtsUrl = new URL("../pkg/alpathfinder.d.ts", import.meta.url);
const pkgSnippetsUrl = new URL("../pkg/snippets/", import.meta.url);
const webJsUrl = new URL("../pkg/web/alpathfinder.js", import.meta.url);
const webDtsUrl = new URL("../pkg/web/alpathfinder.d.ts", import.meta.url);
const webWasmUrl = new URL("../pkg/web/alpathfinder_bg.wasm", import.meta.url);
const webPkgJsonUrl = new URL("../pkg/web/package.json", import.meta.url);
const liveDataUrl = "https://adventure.land/data.js";
const liveCachePath = join(tmpdir(), "alpathfinder-adventureland-data.js");
// Reuse the downloaded data.js file for 24 hours across local test runs
const liveCacheMaxAgeMs = 24 * 60 * 60 * 1000;

function extractDataJsJson(rawText) {
  // Strip the leading "var G = " assignment and trailing semicolon so JSON.parse can read it safely
  const prefixMatch = rawText.match(/^\s*var\s+G\s*=\s*/);
  if (!prefixMatch) {
    return null;
  }
  return rawText.slice(prefixMatch[0].length).replace(/;?\s*$/, "");
}

async function loadLiveGJsonText() {
  try {
    const cacheStats = statSync(liveCachePath);
    const ageMs = Date.now() - cacheStats.mtimeMs;
    if (ageMs >= 0 && ageMs < liveCacheMaxAgeMs) {
      const cachedText = readFileSync(liveCachePath, "utf8");
      const cachedJson = extractDataJsJson(cachedText);
      if (cachedJson !== null) {
        return { isAvailable: true, jsonText: cachedJson };
      }
    }
  } catch {
    // No usable cache file yet; download fresh data.js below
  }

  let response;
  try {
    response = await fetch(liveDataUrl, {
      signal: AbortSignal.timeout(20_000),
    });
  } catch (error) {
    const message = error instanceof Error ? error.message : String(error);
    return {
      isAvailable: false,
      reason: `network request failed (${message})`,
    };
  }

  if (!response.ok) {
    return {
      isAvailable: false,
      reason: `HTTP ${response.status} from ${liveDataUrl}`,
    };
  }

  let rawText;
  try {
    rawText = await response.text();
  } catch (error) {
    const message = error instanceof Error ? error.message : String(error);
    return {
      isAvailable: false,
      reason: `reading response body failed (${message})`,
    };
  }

  const jsonText = extractDataJsJson(rawText);
  if (jsonText === null) {
    return {
      isAvailable: false,
      reason: `response from ${liveDataUrl} did not start with var G`,
    };
  }

  try {
    const tempCachePath = `${liveCachePath}.${process.pid}.tmp`;
    writeFileSync(tempCachePath, rawText, "utf8");
    renameSync(tempCachePath, liveCachePath);
  } catch {
    // Keep running in memory if tmpdir cannot be written
  }

  return { isAvailable: true, jsonText };
}

function createFixtureG() {
  return {
    version: 1,
    npcs: {},
    geometry: {
      main: {
        min_x: -100,
        max_x: 200,
        min_y: -100,
        max_y: 100,
        // Vertical wall at x = 50 splits main into two disconnected rooms
        x_lines: [
          [-100, -100, 100],
          [50, -100, 100],
          [200, -100, 100],
        ],
        y_lines: [
          [-100, -100, 200],
          [100, -100, 200],
        ],
      },
      cave: {
        min_x: -50,
        max_x: 50,
        min_y: -50,
        max_y: 50,
        x_lines: [
          [-50, -50, 50],
          [50, -50, 50],
        ],
        y_lines: [
          [-50, -50, 50],
          [50, -50, 50],
        ],
      },
      skipped: {
        min_x: -50,
        max_x: 50,
        min_y: -50,
        max_y: 50,
        x_lines: [
          [-50, -50, 50],
          [50, -50, 50],
        ],
        y_lines: [
          [-50, -50, 50],
          [50, -50, 50],
        ],
      },
    },
    maps: {
      main: {
        name: "Main",
        spawns: [
          [0, 0],
          [120, 0],
        ],
        doors: [[0, 0, 10, 10, "cave", 0, 0]],
      },
      cave: {
        name: "Cave",
        spawns: [[0, 0]],
        doors: [],
      },
      skipped: {
        name: "Skipped",
        spawns: [[0, 0]],
        doors: [],
      },
    },
  };
}

function defineThrowingGetter(target, key) {
  Object.defineProperty(target, key, {
    enumerable: true,
    get() {
      throw new Error(`Unexpected read of ${key}`);
    },
  });
}

beforeEach(() => {
  ALPathfinder.clear();
});

test("package declares peer dependency, engines, exports, and files", () => {
  const pkgRaw = readFileSync(pkgJsonUrl, "utf8");
  const pkg = JSON.parse(pkgRaw);

  assert.equal(pkg.dependencies, undefined);
  assert.deepEqual(pkg.peerDependencies, {
    "typed-adventureland": ">=0.0.57",
  });
  assert.deepEqual(pkg.engines, { node: ">=18" });
  assert.equal(pkg.exports["."].node.default, "./alpathfinder.js");
  assert.equal(pkg.exports["."].browser.default, "./web/alpathfinder.js");
  assert.equal(pkg.exports["./web"].default, "./web/alpathfinder.js");
  assert.ok(pkg.files.includes("snippets"));
  assert.ok(pkg.files.includes("web"));

  const webPkg = JSON.parse(readFileSync(webPkgJsonUrl, "utf8"));
  assert.deepEqual(webPkg, { type: "module" });

  // Node CJS snippets must not contain ESM export syntax so Node 18/20 require() works
  for (const dirEntry of readdirSync(pkgSnippetsUrl)) {
    const snippetDir = new URL(`${dirEntry}/`, pkgSnippetsUrl);
    for (const fileEntry of readdirSync(snippetDir)) {
      if (!fileEntry.endsWith(".js")) {
        continue;
      }
      const snippetSrc = readFileSync(new URL(fileEntry, snippetDir), "utf8");
      assert.doesNotMatch(snippetSrc, /^export\s+/m);
      assert.match(snippetSrc, /module\.exports\s*=/);
    }
  }
});

test("browser ESM target loads and computes paths", async () => {
  const webDts = readFileSync(webDtsUrl, "utf8");
  assert.match(webDts, /export default function __wbg_init\s*\(/);
  assert.match(webDts, /export class Pathfinder \{/);

  const webMod = await import(webJsUrl.href);
  const wasmBytes = readFileSync(webWasmUrl);
  await webMod.default({ module_or_path: wasmBytes });

  const pf = new webMod.Pathfinder();
  try {
    pf.prepare(createFixtureG());
    assert.equal(pf.isWalkable("main", 0, 0), true);
    assert.equal(pf.isWalkable("main", 50, 0), false);
    const path = pf.getPath("main", 0, 0, "cave", 10, 10, { speed: 60 });
    assert.notEqual(path, null);
    assert.deepEqual(path.at(-1), {
      map: "cave",
      x: 10,
      y: 10,
      method: "move",
    });
  } finally {
    pf.free();
  }
});

test("types match exported WASM functions", () => {
  const dts = readFileSync(pkgDtsUrl, "utf8");

  assert.match(dts, /export function clear\(\): void;/);
  assert.match(dts, /export function prepare\(g: GData, exclude_maps\?: MapKey\[\]\): void;/);
  assert.match(dts, /export function prepareMap\(g: GData, map: MapKey\): boolean;/);
  assert.match(
    dts,
    /export function getPath\([\s\S]*options\?: PathOptions \| number\): PathNode\[\] \| null;/,
  );
  assert.match(dts, /export function removeCheatPath\(/);
  assert.match(dts, /keys\?:\s*ItemKey\[\];/);
  assert.match(dts, /fromInstance\?:\s*string;/);
  assert.match(dts, /toInstance\?:\s*string;/);
  assert.match(dts, /export class Pathfinder \{/);
  assert.match(dts, /free\(\): void;/);
  assert.doesNotMatch(dts, /"unknown"/);
});

test("prepare skips excluded maps", () => {
  const g = createFixtureG();
  // Fail if prepare reads excluded map data or unrelated NPCs
  defineThrowingGetter(g.maps, "skipped");
  defineThrowingGetter(g.geometry, "skipped");
  defineThrowingGetter(g.npcs, "unused_npc");

  ALPathfinder.prepare(g, ["skipped"]);

  assert.equal(ALPathfinder.isWalkable("main", 0, 0), true);
  assert.equal(ALPathfinder.isWalkable("skipped", 0, 0), false);
});

test("prepare rejects non-array exclude list", () => {
  const g = createFixtureG();

  assert.throws(() => {
    ALPathfinder.prepare(g, "skipped");
  });
});

test("prepare skips ignored map data", () => {
  const g = createFixtureG();
  g.maps.skipped = { ignore: true };
  // Fail if prepare converts ignored map fields or geometry
  defineThrowingGetter(g.maps.skipped, "spawns");
  defineThrowingGetter(g.maps.skipped, "doors");
  defineThrowingGetter(g.geometry, "skipped");

  // Maps absent from G.geometry should be skipped before converting spawns
  g.maps.no_geom = {};
  defineThrowingGetter(g.maps.no_geom, "spawns");

  g.maps.cave.ignore = false;

  ALPathfinder.prepare(g);

  assert.equal(ALPathfinder.isWalkable("cave", 0, 0), true);
  assert.equal(ALPathfinder.isWalkable("skipped", 0, 0), false);
  assert.equal(ALPathfinder.isWalkable("no_geom", 0, 0), false);
});

test("prepare preserves state on error", () => {
  ALPathfinder.prepare(createFixtureG());

  assert.throws(() => {
    ALPathfinder.prepare(null);
  });
  assert.throws(() => {
    ALPathfinder.prepare({
      maps: { broken: { spawns: "bad", doors: [] } },
      geometry: { broken: {} },
      npcs: {},
    });
  });

  assert.equal(ALPathfinder.isWalkable("main", 0, 0), true);
  assert.equal(ALPathfinder.isWalkable("cave", 0, 0), true);
});

test("prepare ignores heavy unused G fields and rejects malformed wall lines", () => {
  const g = createFixtureG();
  // Unused Adventure Land rendering and monster fields should never be read across WASM
  defineThrowingGetter(g.geometry.main, "tiles");
  defineThrowingGetter(g.geometry.main, "placements");
  defineThrowingGetter(g.maps.main, "monsters");
  defineThrowingGetter(g.maps.main, "quirks");

  ALPathfinder.prepare(g);
  assert.equal(ALPathfinder.isWalkable("main", 0, 0), true);
  assert.equal(ALPathfinder.isWalkable("main", 50, 0), false);

  // Malformed x_lines or y_lines should throw and keep previously prepared state intact
  const badLineCases = [
    { x_lines: "not_an_array" },
    { x_lines: [[10, 20]] },
    { x_lines: [[10.5, 0, 100]] },
    { y_lines: [[2147483648, 0, 100]] },
  ];
  for (const badGeom of badLineCases) {
    assert.throws(() => {
      ALPathfinder.prepareMap(
        {
          maps: { broken: { spawns: [[0, 0]], doors: [] } },
          geometry: { broken: badGeom },
          npcs: {},
        },
        "broken",
      );
    });
  }
  assert.equal(ALPathfinder.isWalkable("main", 0, 0), true);
});

test("prepare caches transporter for reload", () => {
  const g = createFixtureG();
  g.maps.main.doors = [];
  g.maps.main.npcs = [{ id: "transporter", position: [0, 0] }];
  g.npcs.transporter = { places: { cave: 0, main: 0 } };

  ALPathfinder.prepare(g);

  const wasLoaded = ALPathfinder.prepareMap({ ...g, npcs: {} }, "main");
  assert.equal(wasLoaded, true);

  const path = ALPathfinder.getPath("main", 0, 0, "cave", 10, 10, { speed: 60 });
  assert.notEqual(path, null);
  const transportStep = path.find((step) => step.method === "transport");
  assert.deepEqual(transportStep, {
    map: "cave",
    x: 0,
    y: 0,
    method: "transport",
    spawn: 0,
  });
});

test("prepareMap returns true when loaded", () => {
  const g = createFixtureG();
  const wasLoaded = ALPathfinder.prepareMap(g, "cave");

  assert.equal(wasLoaded, true);
  assert.equal(ALPathfinder.isWalkable("cave", 0, 0), true);
});

test("prepareMap returns false when missing", () => {
  const g = createFixtureG();
  const wasLoaded = ALPathfinder.prepareMap(g, "unknown_map");

  assert.equal(wasLoaded, false);
});

test("prepareMap skips untouched maps", () => {
  const g = createFixtureG();
  // Fail if prepareMap touches unrelated maps or NPC definitions
  defineThrowingGetter(g.maps, "main");
  defineThrowingGetter(g.geometry, "main");
  defineThrowingGetter(g.npcs, "unused_npc");
  defineThrowingGetter(g.npcs, "transporter");

  const wasLoaded = ALPathfinder.prepareMap(g, "cave");

  assert.equal(wasLoaded, true);
  assert.equal(ALPathfinder.isWalkable("cave", 0, 0), true);
});

test("prepareMap wires transporter routes", () => {
  const g = createFixtureG();
  g.maps.main.doors = [];
  g.maps.main.npcs = [{ id: "transporter", position: [0, 0] }];
  g.npcs.transporter = { places: { cave: 0, main: 0 } };
  // Non-transporter NPCs should stay untouched when loading transporter places
  defineThrowingGetter(g.npcs, "unused_npc");

  assert.equal(ALPathfinder.prepareMap(g, "main"), true);
  assert.equal(ALPathfinder.prepareMap(g, "cave"), true);

  const path = ALPathfinder.getPath("main", 0, 0, "cave", 10, 10, { speed: 60 });
  assert.notEqual(path, null);
  const transportStep = path.find((step) => step.method === "transport");
  assert.deepEqual(transportStep, {
    map: "cave",
    x: 0,
    y: 0,
    method: "transport",
    spawn: 0,
  });
});

test("prepareMap ignores inherited prototype keys", () => {
  assert.equal(ALPathfinder.prepareMap(createFixtureG(), "toString"), false);
});

test("prepareMap rejects invalid G container", () => {
  ALPathfinder.prepareMap(createFixtureG(), "cave");

  assert.throws(() => {
    ALPathfinder.prepareMap(null, "cave");
  });
  assert.throws(() => {
    ALPathfinder.prepareMap({ maps: [], geometry: {} }, "cave");
  });
  assert.equal(ALPathfinder.isWalkable("cave", 0, 0), true);
});

test("removeMap unloads a prepared map", () => {
  const g = createFixtureG();
  ALPathfinder.prepareMap(g, "cave");
  ALPathfinder.removeMap("cave");

  assert.equal(ALPathfinder.isWalkable("cave", 0, 0), false);
});

test("getPath crosses door into target", () => {
  const g = createFixtureG();
  ALPathfinder.prepare(g);

  const path = ALPathfinder.getPath("main", 0, 0, "cave", 10, 10, { speed: 60 });

  assert.notEqual(path, null);
  const doorStep = path.find((step) => step.method === "door");
  assert.deepEqual(doorStep, {
    map: "cave",
    x: 0,
    y: 0,
    method: "door",
    spawn: 0,
  });
  assert.deepEqual(path.at(-1), {
    map: "cave",
    x: 10,
    y: 10,
    method: "move",
  });
});

test("getPath accepts numeric speed shorthand", () => {
  const g = createFixtureG();
  ALPathfinder.prepare(g);

  const path = ALPathfinder.getPath("main", 0, 0, "main", 30, 0, 80);

  assert.deepEqual(path, [
    {
      map: "main",
      x: 30,
      y: 0,
      method: "move",
    },
  ]);
});

test("getPath rejects invalid options shape", () => {
  const g = createFixtureG();
  ALPathfinder.prepare(g);

  assert.throws(() => {
    ALPathfinder.getPath("main", 0, 0, "main", 30, 0, { avoidMaps: "cave" });
  });
  assert.throws(() => {
    ALPathfinder.getPath("main", 0, 0, "main", 30, 0, { keys: "cryptkey" });
  });
  assert.throws(() => {
    ALPathfinder.getPath("main", 0, 0, "main", 30, 0, { fromInstance: 123 });
  });
  assert.throws(() => {
    ALPathfinder.getPath("main", 0, 0, "main", 30, 0, { toInstance: true });
  });
});

test("getPath filters key-locked doors", () => {
  const g = createFixtureG();
  g.geometry.crypt = {
    min_x: -50,
    max_x: 50,
    min_y: -50,
    max_y: 50,
    x_lines: [
      [-50, -50, 50],
      [50, -50, 50],
    ],
    y_lines: [
      [-50, -50, 50],
      [50, -50, 50],
    ],
  };
  g.maps.crypt = {
    name: "Crypt",
    spawns: [[0, 0]],
    doors: [],
  };
  g.maps.cave.doors = [[0, 0, 10, 10, "crypt", 0, 0, "key", "cryptkey"]];

  ALPathfinder.prepare(g);

  const defaultPath = ALPathfinder.getPath("cave", 0, 0, "crypt", 10, 10);
  assert.notEqual(defaultPath, null);
  assert.deepEqual(
    defaultPath.find((step) => step.method === "enter"),
    {
      map: "crypt",
      x: 0,
      y: 0,
      method: "enter",
      spawn: 0,
      key: "cryptkey",
    },
  );

  assert.equal(
    ALPathfinder.getPath("cave", 0, 0, "crypt", 10, 10, { keys: [] }),
    null,
  );
  assert.equal(
    ALPathfinder.getPath("cave", 0, 0, "crypt", 10, 10, { keys: ["tombkey"] }),
    null,
  );

  const unlockedPath = ALPathfinder.getPath("cave", 0, 0, "crypt", 10, 10, {
    keys: ["cryptkey"],
  });
  assert.notEqual(unlockedPath, null);
  assert.equal(unlockedPath.at(-1)?.map, "crypt");
});

test("getPath routes across distinct instances", () => {
  const g = createFixtureG();
  g.geometry.crypt = {
    min_x: -50,
    max_x: 50,
    min_y: -50,
    max_y: 50,
    x_lines: [
      [-50, -50, 50],
      [50, -50, 50],
    ],
    y_lines: [
      [-50, -50, 50],
      [50, -50, 50],
    ],
  };
  g.maps.crypt = {
    name: "Crypt",
    spawns: [[0, 0]],
    doors: [[0, 0, 10, 10, "cave", 0, 0]],
  };
  g.maps.cave.doors = [[0, 0, 10, 10, "crypt", 0, 0, "key", "cryptkey"]];

  ALPathfinder.prepare(g);

  const sameInstancePath = ALPathfinder.getPath(
    "crypt",
    10,
    0,
    "crypt",
    25,
    0,
    {
      fromInstance: "inst_a",
      toInstance: "inst_a",
    },
  );
  assert.deepEqual(sameInstancePath, [
    {
      map: "crypt",
      x: 25,
      y: 0,
      method: "move",
    },
  ]);

  const distinctInstancePath = ALPathfinder.getPath(
    "crypt",
    10,
    0,
    "crypt",
    25,
    0,
    {
      fromInstance: "inst_a",
      toInstance: "inst_b",
      keys: ["cryptkey"],
    },
  );
  assert.notEqual(distinctInstancePath, null);
  assert.equal(
    distinctInstancePath.some(
      (step) => step.map === "cave" && step.method === "door",
    ),
    true,
  );
  assert.equal(
    distinctInstancePath.some(
      (step) =>
        step.map === "crypt" &&
        step.method === "enter" &&
        step.key === "cryptkey",
    ),
    true,
  );
  assert.deepEqual(distinctInstancePath.at(-1), {
    map: "crypt",
    x: 25,
    y: 0,
    method: "move",
  });
});

test("findClosestWalkable projects out of wall", () => {
  const g = createFixtureG();
  ALPathfinder.prepareMap(g, "main");

  // (46, 0) sits inside the x = 50 wall strip (41..59), 5 units from x = 41
  const point = ALPathfinder.findClosestWalkable("main", 46, 0);
  const capped = ALPathfinder.findClosestWalkable("main", 46, 0, 3);

  assert.deepEqual(point, { map: "main", x: 41, y: 0 });
  assert.equal(capped, null);
});

test("getSafeWalkTo stops at blocking wall", () => {
  const g = createFixtureG();
  ALPathfinder.prepareMap(g, "main");

  const safePoint = ALPathfinder.getSafeWalkTo("main", 0, 0, 100, 0);

  assert.deepEqual(safePoint, { map: "main", x: 41, y: 0 });
});

test("addCheatPath bridges blocked wall", () => {
  const g = createFixtureG();
  ALPathfinder.prepareMap(g, "main");

  assert.equal(ALPathfinder.canWalkPath("main", 0, 0, 120, 0), false);
  assert.equal(
    ALPathfinder.getPath("main", 0, 0, "main", 120, 0, { avoidTown: true }),
    null,
  );

  ALPathfinder.addCheatPath("main", 0, 0, 120, 0);
  // Adding the reverse direction deduplicates to the same two-way shortcut
  ALPathfinder.addCheatPath("main", 120, 0, 0, 0);

  assert.equal(ALPathfinder.canWalkPath("main", 0, 0, 120, 0), true);
  assert.equal(ALPathfinder.canWalkPath("main", 0.5, 0, 120.5, 0), false);
  assert.equal(ALPathfinder.canWalkPath("main", Number.NaN, 0, 0, 0), false);
  const path = ALPathfinder.getPath("main", 0, 0, "main", 120, 0, {
    avoidTown: true,
  });
  assert.notEqual(path, null);
  assert.deepEqual(path.at(-1), {
    map: "main",
    x: 120,
    y: 0,
    method: "move",
  });

  assert.equal(ALPathfinder.removeCheatPath("main", 120, 0, 0, 0), true);
  assert.equal(ALPathfinder.removeCheatPath("main", 0, 0, 120, 0), false);
  assert.equal(ALPathfinder.canWalkPath("main", 0, 0, 120, 0), false);
  assert.equal(
    ALPathfinder.getPath("main", 0, 0, "main", 120, 0, { avoidTown: true }),
    null,
  );
});

test("clear resets loaded map state", () => {
  const g = createFixtureG();
  ALPathfinder.prepareMap(g, "main");
  ALPathfinder.addCheatPath("main", 0, 0, 120, 0);

  ALPathfinder.clear();

  assert.equal(ALPathfinder.isWalkable("main", 0, 0), false);
  assert.equal(ALPathfinder.canWalkPath("main", 0, 0, 120, 0), false);
});

test("Pathfinder instances keep isolated state", () => {
  const g = createFixtureG();
  ALPathfinder.prepare(g, ["cave"]);

  const pfA = new ALPathfinder.Pathfinder();
  const pfB = new ALPathfinder.Pathfinder();
  try {
    pfA.prepare(g);
    pfA.addCheatPath("main", 0, 0, 120, 0);
    assert.equal(pfB.prepareMap(g, "main"), true);

    assert.equal(pfA.isWalkable("cave", 0, 0), true);
    assert.equal(pfB.isWalkable("cave", 0, 0), false);
    assert.equal(ALPathfinder.isWalkable("cave", 0, 0), false);

    assert.equal(pfA.canWalkPath("main", 0, 0, 120, 0), true);
    assert.equal(pfB.canWalkPath("main", 0, 0, 120, 0), false);
    assert.equal(ALPathfinder.canWalkPath("main", 0, 0, 120, 0), false);

    const bridgedPath = pfA.getPath("main", 0, 0, "main", 120, 0, {
      avoidTown: true,
    });
    assert.notEqual(bridgedPath, null);
    assert.equal(
      pfB.getPath("main", 0, 0, "main", 120, 0, { avoidTown: true }),
      null,
    );

    assert.deepEqual(pfB.findClosestWalkable("main", 46, 0), {
      map: "main",
      x: 41,
      y: 0,
    });
    assert.deepEqual(pfB.getSafeWalkTo("main", 0, 0, 100, 0), {
      map: "main",
      x: 41,
      y: 0,
    });

    pfA.removeMap("cave");
    assert.equal(pfA.isWalkable("cave", 0, 0), false);

    ALPathfinder.clear();
    assert.equal(ALPathfinder.isWalkable("main", 0, 0), false);
    assert.equal(pfB.isWalkable("main", 0, 0), true);

    pfB.clear();
    assert.equal(pfB.isWalkable("main", 0, 0), false);
  } finally {
    pfA.free();
    pfB.free();
  }
});

test("live data.js prepares world routes", async (t) => {
  const liveResult = await loadLiveGJsonText();
  if (!liveResult.isAvailable) {
    console.warn(`Skipping live data.js check: ${liveResult.reason}`);
    t.skip(liveResult.reason);
    return;
  }

  const liveG = JSON.parse(liveResult.jsonText);
  const ignoreMaps = [
    "abtesting",
    "bank_b",
    "bank_u",
    "cgallery",
    "d2",
    "d_e",
    "duelland",
    "shellsisland",
    "ship0",
    "test",
    "old_bank",
    "old_main",
    "original_main",
    "resort",
    "resort_e",
  ];

  ALPathfinder.prepare(liveG, ignoreMaps);

  const [mainX, mainY] = liveG.maps.main.spawns[0];
  const [spookyX, spookyY] = liveG.maps.spookytown.spawns[0];

  assert.equal(ALPathfinder.isWalkable("main", mainX, mainY), true);

  const path = ALPathfinder.getPath(
    "main",
    mainX,
    mainY,
    "spookytown",
    spookyX,
    spookyY,
    { speed: 50 },
  );
  assert.notEqual(path, null);
  const hasTransition = path.some(
    (step) => step.method === "door" || step.method === "transport",
  );
  assert.equal(hasTransition, true);
  // Reaching spawns[0] may finish via town warp, transport, door, or walking depending on map layout
  const finalStep = path.at(-1);
  assert.notEqual(finalStep, undefined);
  assert.equal(finalStep.map, "spookytown");
  assert.equal(finalStep.x, spookyX);
  assert.equal(finalStep.y, spookyY);
});


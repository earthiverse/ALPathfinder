import { readFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { performance } from "node:perf_hooks";
import * as ALPathfinder from "../pkg/alpathfinder.js";

const liveCachePath = join(tmpdir(), "alpathfinder-adventureland-data.js");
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

function loadCachedG() {
  const rawText = readFileSync(liveCachePath, "utf8");
  const jsonText = rawText
    .replace(/^\s*var\s+G\s*=\s*/, "")
    .replace(/;?\s*$/, "");
  return JSON.parse(jsonText);
}

function measure(label, iterations, fn) {
  // Warm up JIT and WASM caches before timing
  const sample = fn();
  const start = performance.now();
  for (let i = 0; i < iterations; i++) {
    fn();
  }
  const elapsedMs = performance.now() - start;
  const avgMs = elapsedMs / iterations;
  return { label, avgMs, sample };
}

function walkDistance(path, startX, startY) {
  if (!path) {
    return null;
  }
  let total = 0;
  let prevX = startX;
  let prevY = startY;
  for (const step of path) {
    if (step.method === "move") {
      total += Math.hypot(step.x - prevX, step.y - prevY);
    }
    prevX = step.x;
    prevY = step.y;
  }
  return total;
}

const G = loadCachedG();

const results = [];
results.push(
  measure("prepare(G, ignoreMaps)", 5, () => {
    ALPathfinder.prepare(G, ignoreMaps);
  }),
);
results.push(
  measure("prepareMap(G, main)", 15, () => ALPathfinder.prepareMap(G, "main")),
);

ALPathfinder.prepare(G, ignoreMaps);

const [mainX, mainY] = G.maps.main.spawns[0];
const [spookyX, spookyY] = G.maps.spookytown.spawns[0];
const [cryptX, cryptY] = G.maps.crypt.spawns[0];
const [winterX, winterY] = G.maps.winterland.spawns[0];

results.push(
  measure("isWalkable(main)", 2000, () => ALPathfinder.isWalkable("main", 100, 100)),
);
results.push(
  measure("canWalkPath(main short)", 2000, () =>
    ALPathfinder.canWalkPath("main", 0, 0, 50, 50),
  ),
);
results.push(
  measure("findClosestWalkable(in wall)", 500, () =>
    ALPathfinder.findClosestWalkable("main", -100, -500),
  ),
);
results.push(
  measure("getSafeWalkTo(main)", 500, () =>
    ALPathfinder.getSafeWalkTo("main", 0, 0, 1000, 1000),
  ),
);
results.push(
  measure("getPath(main->main far)", 40, () =>
    ALPathfinder.getPath("main", -100, -100, "main", 800, 800, { speed: 60 }),
  ),
);
results.push(
  measure("getPath(main->main far, avoidTown)", 40, () =>
    ALPathfinder.getPath("main", -100, -100, "main", 800, 800, {
      speed: 60,
      avoidTown: true,
    }),
  ),
);
results.push(
  measure("getPath(main->main getWithin)", 40, () =>
    ALPathfinder.getPath("main", -100, -100, "main", 800, 800, {
      speed: 60,
      getWithin: 100,
    }),
  ),
);
results.push(
  measure("getPath(main->spookytown)", 40, () =>
    ALPathfinder.getPath("main", mainX, mainY, "spookytown", spookyX, spookyY, {
      speed: 60,
    }),
  ),
);
results.push(
  measure("getPath(main->winterland)", 100, () =>
    ALPathfinder.getPath("main", mainX, mainY, "winterland", winterX, winterY, {
      speed: 60,
    }),
  ),
);
results.push(
  measure("getPath(main->crypt with key)", 40, () =>
    ALPathfinder.getPath("main", mainX, mainY, "crypt", cryptX, cryptY, {
      speed: 60,
      keys: ["cryptkey"],
    }),
  ),
);
results.push(
  measure("getPath(main->crypt NO keys)", 40, () =>
    ALPathfinder.getPath("main", mainX, mainY, "crypt", cryptX, cryptY, {
      speed: 60,
      keys: [],
    }),
  ),
);
results.push(
  measure("getPath(main->spookytown blocked)", 40, () =>
    ALPathfinder.getPath("main", mainX, mainY, "spookytown", spookyX, spookyY, {
      speed: 60,
      avoidMaps: ["halloween", "level2"],
    }),
  ),
);

for (const { label, avgMs, sample } of results) {
  let detail = "";
  if (Array.isArray(sample)) {
    const startX = label.includes("main->main") ? -100 : mainX;
    const startY = label.includes("main->main") ? -100 : mainY;
    const dist = walkDistance(sample, startX, startY);
    detail = `  (steps=${sample.length}, walk=${dist.toFixed(1)}px)`;
  } else if (sample === null) {
    detail = "  (null)";
  }
  console.log(`${label.padEnd(36)} ${avgMs.toFixed(4).padStart(9)} ms${detail}`);
}

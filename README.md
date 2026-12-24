# ALPathfinder

A Rust/WASM Pathfinder for Adventure.Land.

## Usage

1. Run `npm i alpathfinder` to install.
2. Import the pathfinder

```js
import * as ALPathfinder from "alpathfinder";
```

3. Prepare the pathfinder with values from `G` and an optional list of maps you wish to ignore.

```js
const ignoreMaps = [
  "abtesting",
  "bank_b", // NOTE: Don't ignore if you have access
  "bank_u", // NOTE: Don't ignore if you have access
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
ALPathfinder.prepare(parent.G, ignoreMaps);
```

You can also add, reload, or remove individual maps dynamically (such as temporary `zone_*` maps), add walk shortcuts across blocked geometry, or clear all pathfinder state:

```js
const wasLoaded = ALPathfinder.prepareMap(parent.G, "zone_cave_1");
ALPathfinder.removeMap("zone_cave_1");
ALPathfinder.addCheatPath("main", 0, 0, 100, 0);
ALPathfinder.removeCheatPath("main", 0, 0, 100, 0);
ALPathfinder.clear();
```

- `prepareMap(g, map)` returns `true` when the map is loaded and `false` when it is missing from `G` or has invalid geometry or spawns.
- `addCheatPath(map, x_from, y_from, x_to, y_to)` adds a two-way walk shortcut between two points on `map` (can be called before or after `prepare` / `prepareMap`).
- `removeCheatPath(map, x_from, y_from, x_to, y_to)` removes a previously added shortcut in either endpoint order and returns `true` if one was removed.
- `clear()` removes all loaded maps and registered cheat paths.

4. Use the pathfinder

```js
ALPathfinder.canWalkPath(character.map, character.x, character.y, 123, 456)
const path = ALPathfinder.getPath(character.map, character.x, character.y, "spookytown", 0, 0, { speed: character.speed });
ALPathfinder.isWalkable("main", 200, 20)
const closest = ALPathfinder.findClosestWalkable(character.map, character.x, character.y, 5);
const safePoint = ALPathfinder.getSafeWalkTo(character.map, character.x, character.y, 200, 200);
```

- `findClosestWalkable(map, x, y, maxDistance?)` returns the nearest walkable `{ map, x, y }` point or `null`. Omit `maxDistance` to search without a distance cap.
- `getSafeWalkTo(map, x_from, y_from, x_to, y_to)` returns the farthest walkable `{ map, x, y }` point along the straight line from `(x_from, y_from)` toward `(x_to, y_to)`, or `null` if the starting point is not walkable or the map is not loaded.

`getPath` accepts an optional `options` object (or a numeric `speed` shorthand) with any of the following fields:

- `speed`: How fast your character can walk.
- `avoidMaps`: Maps that the path may not enter, pass through, or end on.
- `avoidTown`: Whether to avoid using town warps (defaults to `false`).
- `getWithin`: Stop once within this distance of the target (even if the exact destination is unwalkable).
- `keys`: Item keys your character holds for key-locked doors (omit to allow all key doors; pass `[]` when holding none).
- `fromInstance`: Starting map instance ID (such as `character.in`).
- `toInstance`: Destination map instance ID when routing into a specific dungeon room (when `map_from === map_to` have different room IDs, the path exits and re-enters the map).

```js
const path = ALPathfinder.getPath(character.map, character.x, character.y, "spookytown", 0, 0, {
  speed: character.speed,
  avoidMaps: ["bank_b", "bank_u"],
  avoidTown: true,
  getWithin: 40,
  keys: ["cryptkey"],
  fromInstance: character.in,
});
```

### Isolated `Pathfinder` Instances

The top-level functions share one default pathfinder instance. If you need separate loaded map sets or cheat paths inside the same Node.js process, construct independent `Pathfinder` instances (calling `.free()` if you discard temporary instances):

```js
const customPathfinder = new ALPathfinder.Pathfinder();
customPathfinder.prepare(parent.G, ["test"]);
customPathfinder.addCheatPath("main", 0, 0, 100, 0);

const path = customPathfinder.getPath("main", 0, 0, "main", 100, 0, {
  speed: character.speed,
});
```

## Development

### Build

1. Run `make build` (or run `wasm-pack build --target nodejs` and add `"typed-adventureland": ">=0.0.57"` under `peerDependencies` in `pkg/package.json`).

### Test

1. After building, install the package by referencing the `pkg` directory that was built `npm i ../path/to/alpathfinder/pkg`.

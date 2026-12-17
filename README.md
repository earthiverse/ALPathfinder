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

You can also add, reload, or remove individual maps dynamically (such as temporary `zone_*` maps):

```js
const wasLoaded = ALPathfinder.prepareMap(parent.G, "zone_cave_1");
ALPathfinder.removeMap("zone_cave_1");
```

`prepareMap(g, map)` returns `true` when the map is loaded and `false` when it is missing from `G` or has invalid geometry or spawns.

4. Use the pathfinder

```js
ALPathfinder.canWalkPath(character.map, character.x, character.y, 123, 456)
const path = ALPathfinder.getPath(character.map, character.x, character.y, "spookytown", 0, 0, { speed: character.speed });
pathfinder.isWalkable("main", 200, 20)
const closest = ALPathfinder.findClosestWalkable(character.map, character.x, character.y, 5);
```

`findClosestWalkable(map, x, y, maxDistance?)` returns the nearest walkable `{ map, x, y }` point or `null`. Omit `maxDistance` to search without a distance cap.

`getPath` accepts an optional `options` object with any of the following fields:

- `speed`: How fast your character can walk.
- `avoidMaps`: Maps that the path may not enter, pass through, or end on.
- `avoidTown`: Whether to avoid using town warps (defaults to `false`).
- `getWithin`: Stop once within this distance of the target (even if the exact destination is unwalkable).

```js
const path = ALPathfinder.getPath(character.map, character.x, character.y, "spookytown", 0, 0, {
  speed: character.speed,
  avoidMaps: ["bank_b", "bank_u"],
  avoidTown: true,
  getWithin: 40,
});
```

## Development

### Build

1. Run `wasm-pack build` to build.
2. Add `typed-adventureland` as a dependency

### Test

1. After building, install the package by referencing the `pkg` directory that was built `npm i ../path/to/alpathfinder/pkg`.

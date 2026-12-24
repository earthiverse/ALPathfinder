import { execFileSync } from "node:child_process";
import {
  existsSync,
  readdirSync,
  readFileSync,
  rmSync,
  statSync,
  writeFileSync,
} from "node:fs";
import { join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

const repoRoot = resolve(fileURLToPath(new URL("..", import.meta.url)));
const pkgDir = join(repoRoot, "pkg");
const webDir = join(pkgDir, "web");

function runWasmPack(target, outDir) {
  execFileSync("wasm-pack", ["build", "--target", target, "--out-dir", outDir], {
    cwd: repoRoot,
    stdio: "inherit",
  });
}

function collectJsFiles(dir) {
  if (!existsSync(dir)) {
    return [];
  }
  const files = [];
  for (const entry of readdirSync(dir)) {
    const fullPath = join(dir, entry);
    if (statSync(fullPath).isDirectory()) {
      files.push(...collectJsFiles(fullPath));
    } else if (entry.endsWith(".js")) {
      files.push(fullPath);
    }
  }
  return files;
}

function convertSnippetsToCommonJs(snippetsDir) {
  // wasm-bindgen emits inline_js snippets with ESM "export function" syntax even under
  // --target nodejs, which fails under Node 18/20 require(). Convert them to CommonJS.
  for (const filePath of collectJsFiles(snippetsDir)) {
    const source = readFileSync(filePath, "utf8");
    const exportedNames = [];
    const converted = source.replace(
      /^export\s+function\s+([A-Za-z_$][A-Za-z0-9_$]*)\s*\(/gm,
      (_, name) => {
        exportedNames.push(name);
        return `function ${name}(`;
      },
    );
    if (exportedNames.length === 0) {
      continue;
    }
    const footer = `\nmodule.exports = { ${exportedNames.join(", ")} };\n`;
    writeFileSync(filePath, `${converted.trimEnd()}${footer}`, "utf8");
  }
}

console.log("Cleaning pkg/...");
rmSync(pkgDir, { recursive: true, force: true });

console.log("Building Node.js CommonJS WASM package...");
runWasmPack("nodejs", pkgDir);
convertSnippetsToCommonJs(join(pkgDir, "snippets"));

console.log("Building Browser ESM WASM package...");
runWasmPack("web", webDir);

// Remove duplicate top-level metadata files inside pkg/web/ and mark it as ESM
for (const extraFile of ["README.md", "LICENSE", ".gitignore"]) {
  rmSync(join(webDir, extraFile), { force: true });
}
writeFileSync(
  join(webDir, "package.json"),
  `${JSON.stringify({ type: "module" }, null, 2)}\n`,
  "utf8",
);

const pkgJsonPath = join(pkgDir, "package.json");
const pkg = JSON.parse(readFileSync(pkgJsonPath, "utf8"));
delete pkg.dependencies;

const files = new Set(pkg.files ?? []);
files.add("alpathfinder_bg.wasm");
files.add("alpathfinder_bg.wasm.d.ts");
files.add("alpathfinder.js");
files.add("alpathfinder.d.ts");
if (existsSync(join(pkgDir, "snippets"))) {
  files.add("snippets");
}
files.add("web");

pkg.engines = { node: ">=18" };
pkg.main = "./alpathfinder.js";
pkg.types = "./alpathfinder.d.ts";
pkg.exports = {
  ".": {
    node: {
      types: "./alpathfinder.d.ts",
      default: "./alpathfinder.js",
    },
    browser: {
      types: "./web/alpathfinder.d.ts",
      default: "./web/alpathfinder.js",
    },
    types: "./alpathfinder.d.ts",
    default: "./alpathfinder.js",
  },
  "./web": {
    types: "./web/alpathfinder.d.ts",
    default: "./web/alpathfinder.js",
  },
  "./web/alpathfinder_bg.wasm": "./web/alpathfinder_bg.wasm",
};
pkg.files = [...files];
pkg.peerDependencies = {
  "typed-adventureland": ">=0.0.57",
};

writeFileSync(pkgJsonPath, `${JSON.stringify(pkg, null, 2)}\n`, "utf8");
console.log("Finished building pkg/ (Node CJS + Browser ESM).");

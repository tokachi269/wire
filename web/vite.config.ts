import { defineConfig } from "vite";
import type { Plugin, ViteDevServer } from "vite";
import { svelte } from "@sveltejs/vite-plugin-svelte";
import { execSync, spawn } from "node:child_process";
import { existsSync, readFileSync } from "node:fs";
import net from "node:net";
import os from "node:os";
import path from "node:path";
import { fileURLToPath } from "node:url";
import packageJson from "./package.json" with { type: "json" };
import { housesPlugin } from "./scripts/houses-plugin";
import { computeWasmSourceHash } from "./scripts/wasm-source-hash.mjs";

const webRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)));
const repoRoot = path.resolve(webRoot, "..");
const generatedRoot = path.join(webRoot, "src", "wasm-generated");
const manifestPath = path.join(generatedRoot, "source-hash.txt");
const wasmBuildScript = path.join(webRoot, "scripts", "wasm-build.cmd");
const wasmWatchRoots = [
  path.join(repoRoot, "CMakeLists.txt"),
  path.join(repoRoot, "domains", "wire", "CMakeLists.txt"),
  path.join(repoRoot, "domains", "wire", "include"),
  path.join(repoRoot, "domains", "wire", "src"),
  path.join(repoRoot, "domains", "road", "CMakeLists.txt"),
  path.join(repoRoot, "domains", "road", "include"),
  path.join(repoRoot, "domains", "road", "src"),
  path.join(repoRoot, "domains", "terrain", "CMakeLists.txt"),
  path.join(repoRoot, "domains", "terrain", "include"),
  path.join(repoRoot, "domains", "terrain", "src"),
  path.join(repoRoot, "domains", "roadside", "CMakeLists.txt"),
  path.join(repoRoot, "domains", "roadside", "include"),
  path.join(repoRoot, "domains", "roadside", "src"),
  path.join(webRoot, "wasm"),
  path.join(webRoot, "scripts", "wasm-build.cmd")
];

function readGitValue(command: string, fallback: string): string {
  try {
    return execSync(command, { encoding: "utf8", stdio: ["ignore", "pipe", "ignore"] }).trim() || fallback;
  } catch {
    return fallback;
  }
}

export function buildWireBuildInfo(): {
  commit: string;
  wasmSourceHash: string;
  builtAt: string;
  packageVersion: string;
} {
  return {
    commit: readGitValue("git rev-parse --short=12 HEAD", "unknown"),
    wasmSourceHash: computeWasmSourceHash(),
    builtAt: new Date().toISOString(),
    packageVersion: packageJson.version
  };
}

function readGeneratedWasmSourceHash(): string {
  return existsSync(manifestPath) ? readFileSync(manifestPath, "utf8").trim() : "";
}

export function isWasmSourcePath(changedPath: string): boolean {
  const normalized = path.resolve(changedPath);
  if (normalized.startsWith(path.join(webRoot, "src", "wasm-generated"))) return false;
  if (/^build(-|$)/.test(path.relative(path.join(webRoot, "wasm"), normalized))) return false;
  return wasmWatchRoots.some((root) => normalized === root || normalized.startsWith(`${root}${path.sep}`));
}

function wireWasmDevSyncPlugin(): Plugin {
  let debounce: NodeJS.Timeout | null = null;
  let building = false;
  let queued = false;
  // Hashing every source file stalls the server, and the page waits for it.
  let served: ReturnType<typeof buildWireBuildInfo> | null = null;

  function scheduleBuild(server: ViteDevServer, changedPath: string): void {
    if (!isWasmSourcePath(changedPath)) return;
    served = null;
    if (debounce !== null) clearTimeout(debounce);
    debounce = setTimeout(() => void buildIfStale(server), 500);
  }

  async function buildIfStale(server: ViteDevServer): Promise<void> {
    if (building) {
      queued = true;
      return;
    }
    const expected = computeWasmSourceHash();
    const actual = readGeneratedWasmSourceHash();
    if (actual === expected) return;

    building = true;
    server.config.logger.info(`WASM is stale (${actual || "missing"} -> ${expected}); rebuilding.`);
    try {
      await new Promise<void>((resolve, reject) => {
        const child = spawn(wasmBuildScript, ["quick"], {
          cwd: webRoot,
          stdio: "inherit",
          shell: true
        });
        // The compilers take every core, and the page being opened needs one.
        if (child.pid !== undefined) os.setPriority(child.pid, os.constants.priority.PRIORITY_BELOW_NORMAL);
        child.on("error", reject);
        child.on("exit", (code) => {
          if (code === 0) resolve();
          else reject(new Error(`WASM build failed with exit code ${code ?? "unknown"}`));
        });
      });
      server.config.logger.info("WASM rebuilt; reloading the browser.");
      server.ws.send({ type: "full-reload" });
    } catch (error) {
      server.config.logger.error(error instanceof Error ? error.message : String(error));
    } finally {
      building = false;
      if (queued) {
        queued = false;
        await buildIfStale(server);
      }
    }
  }

  return {
    name: "wire-wasm-dev-sync",
    apply: "serve",
    configureServer(server) {
      server.watcher.add(wasmWatchRoots);
      server.watcher.on("add", (changedPath) => scheduleBuild(server, changedPath));
      server.watcher.on("change", (changedPath) => scheduleBuild(server, changedPath));
      server.watcher.on("unlink", (changedPath) => scheduleBuild(server, changedPath));
      server.middlewares.use("/__wire_build_info", (_request, response) => {
        response.setHeader("content-type", "application/json");
        response.setHeader("cache-control", "no-store");
        served ??= buildWireBuildInfo();
        response.end(JSON.stringify(served));
      });
    }
  };
}

// The server listens on one of the two addresses "localhost" stands for, and
// Windows takes 0.2 s or more to give up on the other at every new connection.
function bothLoopbacksPlugin(): Plugin {
  return {
    name: "wire-both-loopbacks",
    apply: "serve",
    configureServer(server) {
      const http = server.httpServer;
      if (http === null) return;
      http.once("listening", () => {
        const address = http.address();
        if (address === null || typeof address === "string") return;
        const other = address.address === "::1" ? "127.0.0.1" : address.address === "127.0.0.1" ? "::1" : null;
        if (other === null) return;
        const second = net.createServer((socket) => void http.emit("connection", socket));
        second.on("error", (error) => server.config.logger.warn(`Not listening on ${other}: ${error.message}`));
        second.listen(address.port, other);
        http.once("close", () => second.close());
      });
    }
  };
}

const buildInfo = buildWireBuildInfo();

export default defineConfig({
  base: "/wire/",
  define: {
    __WIRE_BUILD_INFO__: JSON.stringify(buildInfo)
  },
  plugins: [bothLoopbacksPlugin(), wireWasmDevSyncPlugin(), housesPlugin(repoRoot), svelte()]
});

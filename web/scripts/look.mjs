// Pictures of the sample town to hold against photographs: docs/looks.md says how.
import { spawn } from "node:child_process";
import { existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { parseArgs } from "node:util";

const WEB = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const OUT = path.resolve(WEB, "../out/look");
const BROWSERS = [
  process.env.BROWSER,
  "C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe",
  "C:/Program Files/Google/Chrome/Application/chrome.exe"
];
const EYE_M = 1.5;
const wait = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

/** Every function here runs in the page. */
const PAGE = `(${(async () => {
  const load = (part) => import(performance.getEntriesByType("resource").find(({ name }) => name.includes(part)).name);
  const [{ Daylight }, { CameraRig }, { WireBridge }, { ServiceParts }, { houseKind }] = await Promise.all(
    ["/src/render/sky.ts", "/src/render/cameraRig.ts", "/src/bridge/wire.ts", "/src/render/serviceParts.ts", "/src/render/houseSurface.ts"].map(load));
  const seen = {};
  const watch = (type, method, take) => {
    const own = type.prototype[method];
    type.prototype[method] = function (...given) {
      const result = own.apply(this, given);
      take(this, result);
      return result;
    };
  };
  watch(Daylight, "render", (day) => (seen.day = day));
  watch(CameraRig, "update", (rig) => (seen.rig = rig));
  for (const method of Object.getOwnPropertyNames(WireBridge.prototype))
    if (method !== "constructor" && typeof Object.getOwnPropertyDescriptor(WireBridge.prototype, method).value === "function")
      watch(WireBridge, method, (bridge) => (seen.bridge = bridge));
  watch(ServiceParts, "update", (parts) => { if (parts.coats.size > 0) seen.slopes = parts; });

  const point = (x, y, z) => ({ x, y, z });
  const spread = (all, count) => all.length <= count ? all : Array.from({ length: count }, (_, i) => all[Math.floor((i + 0.5) * all.length / count)]);
  /** One of every kind first, then the others. */
  const everyKind = (all, count) => {
    const kinds = new Map();
    for (const one of all) kinds.set(one.kind, [...(kinds.get(one.kind) ?? []), one]);
    const rows = [...kinds.values()].map((row) => spread(row, count));
    const taken = [];
    for (let turn = 0; taken.length < Math.min(count, all.length) && turn < count; turn++)
      for (const row of rows) if (row[turn] && taken.length < count) taken.push(row[turn]);
    return taken;
  };
  const apart = (all, leastM) => all.reduce((kept, one) =>
    kept.some((other) => other.kind === one.kind && Math.hypot(other.x - one.x, other.y - one.y) < leastM) ? kept : [...kept, one], []);
  const roads = () => {
    const whole = new Map();
    for (const line of seen.lines) whole.set(line.id, [...(whole.get(line.id) ?? []), line]);
    return [...whole.values()].map((lines) => ({
      lines, halfM: lines[0].pickHalfWidthM, longM: lines.reduce((sum, l) => sum + Math.hypot(l.endX - l.startX, l.endY - l.startY), 0)
    }));
  };
  const nearest = ({ x, y }) => {
    let best = { offM: Infinity };
    for (const l of seen.lines) {
      const [dx, dy] = [l.endX - l.startX, l.endY - l.startY];
      const longM = Math.hypot(dx, dy);
      const t = Math.min(Math.max(((x - l.startX) * dx + (y - l.startY) * dy) / (longM * longM), 0), 1);
      const at = point(l.startX + dx * t, l.startY + dy * t, l.startZ + (l.endZ - l.startZ) * t);
      const offM = Math.hypot(at.x - x, at.y - y);
      if (offM < best.offM) best = { offM, at, along: [dx / longM, dy / longM] };
    }
    return best;
  };
  /** From the middle of the road, so that no wall stands between. */
  const fromRoad = (to, awayM, eyeM, toward = null) => {
    const { at, along } = nearest(to);
    const way = toward && toward[0] * along[0] + toward[1] * along[1] < 0 ? -1 : 1;
    return [point(at.x + along[0] * awayM * way, at.y + along[1] * awayM * way, at.z + eyeM), to];
  };
  const instances = (material) => {
    const found = [];
    seen.day.scene.traverse((mesh) => {
      if (!mesh.isInstancedMesh || mesh.material.name !== material) return;
      for (let i = 0; i < mesh.count; i++) {
        const m = mesh.instanceMatrix.array.subarray(i * 16, i * 16 + 16);
        found.push({ ...point(m[12], m[13], m[14]), faces: [m[0], m[1]], kind: mesh.geometry.attributes.position.count });
      }
    });
    return found;
  };
  /** The middles of what lies together in a mesh and is of a kind. */
  const pieces = (attribute, kindOf) => {
    const found = [];
    seen.day.scene.traverse(({ geometry, matrixWorld }) => {
      const kinds = geometry?.attributes?.[attribute];
      if (!kinds) return;
      const { position } = geometry.attributes;
      let last = null;
      for (let i = 0; i < kinds.count; i++) {
        const [kind, key] = kindOf(kinds, i);
        if (kind === null) { last = null; continue; }
        if (last?.key !== key) found.push(last = { kind, key, n: 0, x: 0, y: 0, z: 0 });
        last.n += 1;
        last.x += position.getX(i) + matrixWorld.elements[12];
        last.y += position.getY(i) + matrixWorld.elements[13];
        last.z += position.getZ(i) + matrixWorld.elements[14];
      }
    });
    return found.map(({ kind, n, x, y, z }) => ({ kind, n, ...point(x / n, y / n, z / n) }));
  };

  const madeOf = (name) => pieces("made", (made, i) => [made.array[i * 4] === houseKind(name) ? 0 : null, 0]);

  const sets = {
    /** The whole from above and from the height of a roof. */
    town: (count) => {
      const ends = seen.lines.flatMap((l) => [point(l.startX, l.startY, l.startZ), point(l.endX, l.endY, l.endZ)]);
      const middle = (axis) => (Math.min(...ends.map((p) => p[axis])) + Math.max(...ends.map((p) => p[axis]))) / 2;
      const to = point(middle("x"), middle("y"), ends[0].z);
      const ways = Math.max(count - 1, 1);
      return [[point(to.x, to.y - 1, to.z + 260), to], ...Array.from({ length: ways }, (_, i) => {
        const turn = (i + 0.3) / ways * 2 * Math.PI;
        const [awayM, highM] = i % 2 ? [150, 75] : [70, 28];
        return [point(to.x + awayM * Math.cos(turn), to.y + awayM * Math.sin(turn), to.z + highM), to];
      })].slice(0, count);
    },
    /** Along roads from the narrowest to the widest. */
    streets: (count) => spread(roads().filter(({ longM }) => longM > 25).sort((a, b) => a.halfM - b.halfM), count).map(({ lines }, i) => {
      const l = i % 2 ? lines[0] : lines[lines.length - 1];
      const [from, to] = i % 2 ? [point(l.startX, l.startY, l.startZ), point(l.endX, l.endY, l.endZ)] : [point(l.endX, l.endY, l.endZ), point(l.startX, l.startY, l.startZ)];
      const longM = Math.hypot(to.x - from.x, to.y - from.y);
      const [ux, uy] = [(to.x - from.x) / longM, (to.y - from.y) / longM];
      return [point(from.x + ux * 4, from.y + uy * 4, from.z + EYE_M), point(from.x + ux * 24, from.y + uy * 24, from.z + EYE_M + 0.6)];
    }),
    houses: (count) => spread(apart(madeOf("door"), 5), count).map((door, i) => {
      const [from] = fromRoad(door, i % 2 ? 6 : -6, EYE_M);
      return [from, { ...door, z: from.z + 1 }];
    }),
    poles: (count) => spread(seen.poles, count).map(({ positionX, positionY, positionZ }, i) =>
      fromRoad(point(positionX, positionY, positionZ + (i % 2 ? 8.5 : 7)), i % 2 ? 4 : 9, EYE_M)),
    signs: (count) => everyKind(apart(instances("sign_face"), 1), count).map((sign) => fromRoad(sign, 4.5, EYE_M, sign.faces)),
    mirrors: (count) => spread(apart(instances("mirror_glass").map((glass) => ({ ...glass, kind: 0 })), 1.5), count).map((glass) => {
      const longM = Math.hypot(...glass.faces);
      const [x, y] = glass.faces.map((v) => v / longM * 7);
      const { at } = nearest(point(glass.x + x, glass.y + y));
      return [point(at.x, at.y, at.z + EYE_M), { ...glass, z: at.z + 1.5 }];
    }),
    marks: (count) => everyKind(pieces("mark", (marks, i) => {
      const kind = Math.floor(marks.getZ(i) + 0.001);
      return [kind === 0 || kind >= 10 ? kind : null, [marks.getX(i), marks.getY(i), marks.getZ(i), marks.getW(i)].join()];
    }), count).map((mark) => [point(mark.x - 0.1, mark.y - 1.3, mark.z + 1.3), mark]),
    slopes: (count) => everyKind([...(seen.slopes?.cells.values() ?? [])].flatMap(({ parts }) => parts.map(({ kind, pose }) =>
      ({ kind: kind.split("_")[0], ...point(pose[0], pose[1], pose[2]) }))), count).map((slope) => fromRoad(slope, 2.2, 0.9)),
    garbage: (count) => spread(apart(madeOf("net"), 3), count).map((place) => fromRoad(place, 1.2, EYE_M))
  };
  window.look = {
    ready: () => {
      if (!seen.day || !seen.rig || !seen.bridge || document.querySelector(".work-progress") !== null) return false;
      // To ask for the scene would take from the page what changed since it last asked.
      seen.poles = seen.bridge.poleList.list;
      if (seen.poles.length === 0) return false;
      seen.lines ??= seen.bridge.roadScene().centerlineSegments;
      return true;
    },
    sets: Object.keys(sets),
    places: (name, count) => sets[name](count),
    stand: ([from, to]) => seen.rig.place(from, to),
    shapes: () => seen.day.renderer.info.memory.geometries
  };
})})()`.replaceAll("EYE_M", String(EYE_M));

/** Small pictures side by side, drawn by the browser itself. */
const SHEET = `(${(async (pictures, across, wide) => {
  const images = await Promise.all(pictures.map(async (data) => createImageBitmap(await (await fetch(`data:image/jpeg;base64,${data}`)).blob())));
  const high = Math.round(wide * images[0].height / images[0].width);
  const sheet = new OffscreenCanvas(wide * Math.min(across, images.length), high * Math.ceil(images.length / across));
  const pen = sheet.getContext("2d");
  images.forEach((image, i) => {
    const [x, y] = [(i % across) * wide, Math.floor(i / across) * high];
    pen.drawImage(image, x, y, wide, high);
    pen.font = "bold 18px sans-serif";
    pen.lineWidth = 4;
    pen.strokeText(i + 1, x + 8, y + 22);
    pen.fillStyle = "white";
    pen.fillText(i + 1, x + 8, y + 22);
  });
  const bytes = new Uint8Array(await (await sheet.convertToBlob({ type: "image/jpeg", quality: 0.85 })).arrayBuffer());
  let text = "";
  for (let i = 0; i < bytes.length; i += 8192) text += String.fromCharCode(...bytes.subarray(i, i + 8192));
  return btoa(text);
})})`;

async function openBrowser(size) {
  const exe = BROWSERS.find((file) => file && existsSync(file));
  if (!exe) throw new Error("no browser: name one in BROWSER");
  const profile = mkdtempSync(path.join(tmpdir(), "look-"));
  const child = spawn(exe, ["--headless=new", "--remote-debugging-port=0", `--user-data-dir=${profile}`, "--no-first-run", "--enable-gpu", "about:blank"], { stdio: "ignore" });
  const portFile = path.join(profile, "DevToolsActivePort");
  let page;
  for (let tries = 0; tries < 80 && !page; tries++) {
    await wait(250);
    if (!existsSync(portFile)) continue;
    const [port] = readFileSync(portFile, "utf8").split("\n");
    page = (await (await fetch(`http://127.0.0.1:${port}/json`)).json()).find(({ type }) => type === "page");
  }
  if (!page) throw new Error("the browser does not answer");
  const socket = new WebSocket(page.webSocketDebuggerUrl);
  await new Promise((resolve) => { socket.onopen = resolve; });
  const asked = new Map();
  let last = 0;
  socket.onmessage = ({ data }) => {
    const { id, result, error } = JSON.parse(data);
    if (!asked.has(id)) return;
    const { resolve, reject } = asked.get(id);
    asked.delete(id);
    if (error) reject(new Error(error.message)); else resolve(result);
  };
  const send = (method, params = {}) => new Promise((resolve, reject) => {
    asked.set(++last, { resolve, reject });
    socket.send(JSON.stringify({ id: last, method, params }));
  });
  const ask = async (expression) => {
    const { result, exceptionDetails } = await send("Runtime.evaluate", { expression, awaitPromise: true, returnByValue: true });
    if (exceptionDetails) throw new Error(exceptionDetails.exception?.description ?? exceptionDetails.text);
    return result.value;
  };
  await send("Page.enable");
  await send("Emulation.setDeviceMetricsOverride", { ...size, deviceScaleFactor: 1, mobile: false });
  return {
    send, ask,
    picture: async () => (await send("Page.captureScreenshot", { format: "jpeg", quality: 88 })).data,
    close: async () => {
      const gone = new Promise((resolve) => child.once("exit", resolve));
      await send("Browser.close").catch(() => child.kill());
      await Promise.race([gone, wait(3000)]);
      try { rmSync(profile, { recursive: true, force: true, maxRetries: 5 }); } catch { /* Left to the system. */ }
    }
  };
}

async function until(what, mostMs, ask) {
  const end = Date.now() + mostMs;
  while (Date.now() < end) {
    if (await ask()) return;
    await wait(300);
  }
  throw new Error(`waited too long for ${what}`);
}

const { values, positionals } = parseArgs({
  allowPositionals: true,
  options: { url: { type: "string" }, count: { type: "string", default: "9" }, at: { type: "string" }, width: { type: "string", default: "1280" }, height: { type: "string", default: "800" } }
});
const count = Number(values.count);
let server = null;
let browser = null;
for (const signal of ["SIGINT", "SIGTERM", "SIGBREAK"]) process.once(signal, () => void browser?.close().then(() => process.exit(1)));
try {
  if (!values.url) {
    const { createServer } = await import("vite");
    server = await createServer({ root: WEB, configFile: path.join(WEB, "vite.config.ts"), logLevel: "error", server: { port: 5290, open: false, hmr: false, watch: null } });
    await server.listen();
  }
  const origin = values.url ?? server.resolvedUrls.local[0];
  browser = await openBrowser({ width: Number(values.width), height: Number(values.height) });
  const { ask, send, picture } = browser;
  // A page in the making loads more files than are remembered by themselves.
  await send("Page.addScriptToEvaluateOnNewDocument", { source: "performance.setResourceTimingBufferSize(4000)" });
  await send("Page.navigate", { url: new URL("?sample=town", origin).href });
  await until("the page", 60_000, () => ask(`document.querySelector("canvas") !== null`));
  await ask(PAGE);
  let told = "";
  await until("the town", 900_000, async () => {
    const doing = (await ask(`document.querySelector(".work-progress")?.innerText ?? ""`)).replaceAll("\n", " ");
    const what = doing.replace(/[\d/ ]+/g, "");
    if (what !== told) console.log(doing);
    told = what;
    return ask("look.ready()");
  });
  await ask(`dispatchEvent(new KeyboardEvent("keydown", { code: "KeyH", key: "h", bubbles: true }))`);
  await ask(`document.head.append(Object.assign(document.createElement("style"), { textContent: ".bare-hint { display: none }" }))`);

  // What is near comes in full some frames later.
  const settled = async () => {
    let shapes = -1;
    for (let still = 0, tries = 0; still < 3 && tries < 16; tries++) {
      await wait(300);
      const now = await ask("look.shapes()");
      still = now === shapes ? still + 1 : 0;
      shapes = now;
    }
  };
  await settled();
  const names = values.at ? ["at"] : positionals.length > 0 ? positionals : await ask("look.sets");
  for (const name of names) {
    const places = values.at
      ? [values.at.split(" ").map((part) => { const [x, y, z] = part.split(",").map(Number); return { x, y, z }; })]
      : await ask(`look.places(${JSON.stringify(name)}, ${count})`);
    if (places.length === 0) { console.log(`${name}: none in this town`); continue; }
    const folder = path.join(OUT, name);
    rmSync(folder, { recursive: true, force: true });
    mkdirSync(folder, { recursive: true });
    const pictures = [];
    for (const [i, place] of places.entries()) {
      await ask(`look.stand(${JSON.stringify(place)})`);
      await settled();
      pictures.push(await picture());
      writeFileSync(path.join(folder, `${i + 1}.jpg`), Buffer.from(pictures[i], "base64"));
      const [from, to] = place.map(({ x, y, z }) => [x, y, z].map((v) => v.toFixed(1)).join());
      console.log(`${name} ${i + 1}: --at="${from} ${to}"`);
    }
    const sheet = path.join(OUT, `${name}.jpg`);
    writeFileSync(sheet, Buffer.from(await ask(`${SHEET}(${JSON.stringify(pictures)}, 3, 640)`), "base64"));
    console.log(sheet);
  }
} catch (error) {
  console.error(error.message);
  process.exitCode = 1;
} finally {
  await browser?.close();
  await server?.close();
}
process.exit();

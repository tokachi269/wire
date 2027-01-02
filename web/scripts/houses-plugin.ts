import { spawn, type ChildProcess } from "node:child_process";
import { createReadStream, existsSync } from "node:fs";
import type { IncomingMessage, ServerResponse } from "node:http";
import path from "node:path";
import { createInterface, type Interface } from "node:readline";
import type { Plugin } from "vite";

const FILE = /^\/([0-9a-f]{32}\.(?:mesh|near|mid|far|rough|plant))$/;

/** Hands requests for houses to the generator next door. docs/houses/architecture.md. */
export function housesPlugin(
  repoRoot: string,
  [program, ...args] = [process.env.PYTHON ?? "python", path.join(repoRoot, "tools", "houses", "serve.py")]
): Plugin {
  const out = path.join(repoRoot, "out", "houses");
  let maker: { child: ChildProcess; lines: Interface; error: string } | null = null;
  let turn: Promise<void> = Promise.resolve();

  const start = () => {
    const child = spawn(program, [...args, "--out", out], {
      env: { ...process.env, PYTHONDONTWRITEBYTECODE: "1", PYTHONIOENCODING: "utf-8" },
      stdio: ["pipe", "pipe", "pipe"],
      windowsHide: true
    });
    const made = { child, lines: createInterface({ input: child.stdout! }), error: "" };
    child.on("error", (error) => (made.error = `${program}: ${error.message}`));
    child.stdin!.on("error", () => undefined);
    child.stderr!.on("data", (text: Buffer) => (made.error = `${made.error}${text}`.slice(-2000)));
    child.once("close", () => {
      if (maker === made) maker = null;
    });
    return made;
  };

  /** Passes on what the generator says. Whether it has to be asked again. */
  const ask = (body: string, tell: (line: string) => void): Promise<boolean> => {
    const { child, lines } = (maker ??= start());
    const running = maker;
    return new Promise((resolve) => {
      const end = (again: boolean) => {
        lines.off("line", hear);
        child.off("close", stopped);
        resolve(again);
      };
      const hear = (line: string) => {
        const said = JSON.parse(line) as Record<string, unknown>;
        if (said.stale === true) {
          if (maker === running) maker = null;
          return end(true);
        }
        tell(line);
        if (said.lot === undefined && said.sites === undefined) end(false);
      };
      const stopped = () => {
        tell(JSON.stringify({ failed: running.error.trim().split("\n").at(-1) || "the house generator stopped" }));
        end(false);
      };
      lines.on("line", hear);
      child.once("close", stopped);
      child.stdin!.write(`${body}\n`);
    });
  };

  const bodyOf = async (request: IncomingMessage): Promise<unknown> => {
    const parts: Buffer[] = [];
    for await (const part of request) parts.push(part as Buffer);
    return JSON.parse(Buffer.concat(parts).toString("utf8"));
  };

  const look = async (request: IncomingMessage, response: ServerResponse) => {
    const seen = await bodyOf(request);
    maker?.child.stdin!.write(`${JSON.stringify({ seen })}\n`);
    response.statusCode = 204;
    response.end();
  };

  const build = async (request: IncomingMessage, response: ServerResponse) => {
    const body = JSON.stringify(await bodyOf(request));
    response.setHeader("content-type", "application/x-ndjson");
    response.setHeader("cache-control", "no-store");
    const before = turn;
    let done!: () => void;
    turn = new Promise((resolve) => (done = resolve));
    await before;
    const gone = () => {
      if (!response.writableEnded) maker?.child.stdin!.write(`${JSON.stringify({ gone: true })}\n`);
    };
    response.once("close", gone);
    try {
      const tell = (line: string) => void response.write(`${line}\n`);
      if (!response.destroyed && await ask(body, tell)) await ask(body, tell);
    } finally {
      response.off("close", gone);
      done();
      response.end();
    }
  };

  return {
    name: "wire-houses",
    apply: "serve",
    configureServer(server) {
      server.httpServer?.once("close", () => maker?.child.kill());
      // It takes seconds to be ready for the first page.
      maker = start();
      server.middlewares.use("/__wire_houses", (request, response) => {
        const file = FILE.exec(request.url ?? "")?.[1];
        if (request.method === "GET" && file !== undefined && existsSync(path.join(out, file))) {
          response.setHeader("content-type", "application/octet-stream");
          // The name is made from everything that decides what is in it.
          response.setHeader("cache-control", "max-age=31536000, immutable");
          createReadStream(path.join(out, file)).pipe(response);
        } else if (request.method === "POST" && request.headers["content-type"] === "application/json") {
          (request.url === "/seen" ? look : build)(request, response).catch((error: unknown) => {
            response.statusCode = 400;
            response.end(String(error));
          });
        } else {
          response.statusCode = 404;
          response.end();
        }
      });
    }
  };
}

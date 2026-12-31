import { spawnSync } from "node:child_process";

const saved = spawnSync("npx vitest run tests/savedTown.test.ts -t \"as it was laid\"", {
  shell: true, stdio: "inherit", env: { ...process.env, SAVE_TOWN: "1" }
});
process.exit(saved.status ?? 1);

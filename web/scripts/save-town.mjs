import { spawnSync } from "node:child_process";

const [test, name, flag] = process.argv[2] === "houses"
  ? ["townLots", "404", "PUBLISH_HOUSES"]
  : ["savedTown", "as it was laid", "SAVE_TOWN"];
const saved = spawnSync(`npx vitest run tests/${test}.test.ts -t "${name}"`, {
  shell: true, stdio: "inherit", env: { ...process.env, [flag]: "1" }
});
process.exit(saved.status ?? 1);
